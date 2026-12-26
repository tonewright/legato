// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Rest-space collision geometry shared by authoring and simulation.
use legato_math::Vec3;

/// A line segment with a fixed rest radius, attached to one animated slot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Capsule {
    /// Palette index driving this capsule.
    pub slot: usize,
    /// First endpoint at rest in scene units.
    pub from: Vec3,
    /// Second endpoint at rest in scene units.
    pub to: Vec3,
    /// Positive rest radius in scene units.
    pub radius: f64,
}

/// A connected chain of tapered segments. For N slots, supply N+1 rest joints and
/// 2N+1 positive radii alternating between joint and segment midpoint, starting at joint zero.
#[derive(Clone, Debug, PartialEq)]
pub struct Collider {
    /// Animated palette slot per segment.
    pub slots: Vec<usize>,
    /// Connected rest joints in chain order.
    pub at: Vec<Vec3>,
    /// Radius samples along the chain.
    pub radii: Vec<f64>,
}

/// Errors returned when preparing articulated cloth contacts.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DrapeError {
    /// Articulated contact needs a full-strength display pose.
    Influence,
    /// Supply at least one root and one collider.
    Empty,
    /// The selection contains a missing or non-root bone.
    InvalidRoot(usize),
    /// A collider has invalid dimensions, a degenerate segment or invalid radius samples.
    InvalidCollider(usize),
    /// No selected cloth point lies in the support of a collider.
    NoContacts,
    /// The selected field cannot be indexed on this platform.
    TooLarge,
}
