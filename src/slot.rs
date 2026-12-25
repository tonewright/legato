// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! A palette's slot as the drivers read and write it: a bone as packed rows, or as the math holds it.

use crate::linear::Affine;

/// Availability of animated slots. In a sparse palette, bit zero of the first word represents slot
/// zero. A missing word marks all its slots unavailable.
#[derive(Clone, Copy, Debug)]
pub enum Held<'a> {
    /// Every slot holds one.
    Every,
    /// Those whose bit is set.
    Bits(&'a [u64]),
}

impl Held<'_> {
    /// Whether a pose is available for this slot.
    #[inline]
    pub fn has(self, slot: usize) -> bool {
        match self {
            Held::Every => true,
            Held::Bits(bits) => bits.get(slot / 64).is_some_and(|w| w >> (slot % 64) & 1 != 0),
        }
    }
}

/// One slot of a palette as a program reads and writes it.
pub trait Slot: Copy {
    /// The bone it holds.
    fn affine(&self) -> Affine;
    /// Its three rows, as packed floats.
    #[inline]
    fn rows(&self) -> [[f32; 4]; 3] {
        self.affine().rows()
    }
    /// The slot holding `to`.
    fn of(to: Affine) -> Self;
}

/// A bone as packed rows: three rows of four floats.
impl Slot for [f32; 12] {
    #[inline]
    fn affine(&self) -> Affine {
        let r = self;
        Affine::from_rows(&[[r[0], r[1], r[2], r[3]], [r[4], r[5], r[6], r[7]], [r[8], r[9], r[10], r[11]]])
    }

    #[inline]
    fn rows(&self) -> [[f32; 4]; 3] {
        let r = self;
        [[r[0], r[1], r[2], r[3]], [r[4], r[5], r[6], r[7]], [r[8], r[9], r[10], r[11]]]
    }

    #[inline]
    fn of(to: Affine) -> Self {
        let [a, b, c] = to.rows();
        [a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3], c[0], c[1], c[2], c[3]]
    }
}

impl Slot for Affine {
    #[inline]
    fn affine(&self) -> Affine {
        *self
    }

    #[inline]
    fn of(to: Affine) -> Self {
        to
    }
}
