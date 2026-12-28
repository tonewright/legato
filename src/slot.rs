// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Conversions between palette entries and affine transforms.

use legato_math::Affine;

/// Borrowed animated transforms for one step. No references survive the call.
#[derive(Clone, Copy, Debug)]
pub struct Pose<'a, T: Slot> {
    pub(crate) palette: &'a [T],
    pub(crate) rows: Option<&'a [T]>,
    pub(crate) mask: Option<&'a [u64]>,
    pub(crate) colliders: Option<&'a [u64]>,
    pub(crate) travel: [f64; 3],
}

impl<'a, T: Slot> Pose<'a, T> {
    /// Start with all slots present and no additional root displacement.
    pub fn new(palette: &'a [T]) -> Self {
        Self { palette, rows: None, mask: None, colliders: None, travel: [0.0; 3] }
    }

    /// Supply compact bone transforms in definition order. Collision slots still use the palette.
    pub fn with_rows(mut self, rows: &'a [T]) -> Self {
        self.rows = Some(rows);
        self
    }

    /// Available palette slots for spring bones and drivers, least significant bit first. Missing words mean absent slots.
    pub fn with_mask(mut self, bits: &'a [u64]) -> Self {
        self.mask = Some(bits);
        self
    }

    /// Articulated cloth colliders by definition index. A missing bit disables the whole chain.
    /// Simple capsule contacts remain active.
    pub fn with_active_colliders(mut self, bits: &'a [u64]) -> Self {
        self.colliders = Some(bits);
        self
    }

    /// Spring root displacement since the previous frame, only when absent from the pose.
    pub fn with_travel(mut self, travel: [f64; 3]) -> Self {
        self.travel = travel;
        self
    }

    pub(crate) fn bone_row(&self, index: usize, slot: usize) -> Option<Affine> {
        self.has(slot).then(|| match self.rows {
            Some(rows) => rows[index].affine(),
            None => self.palette[slot].affine(),
        })
    }

    pub(crate) fn has(&self, slot: usize) -> bool {
        enabled(self.mask, slot)
    }
}

pub(crate) fn enabled(mask: Option<&[u64]>, index: usize) -> bool {
    mask.is_none_or(|bits| bits.get(index / 64).is_some_and(|w| w >> (index % 64) & 1 != 0))
}

/// A transform format that Legato can read and write.
pub trait Slot: Copy {
    /// Decode the bind-to-current transform.
    fn affine(&self) -> Affine;
    /// Encode the given transform or additive delta.
    fn of(to: Affine) -> Self;
}

/// Three row-major rows with translation in the fourth column.
impl Slot for [f32; 12] {
    #[inline]
    fn affine(&self) -> Affine {
        let r = self;
        Affine::from_rows(&[[r[0], r[1], r[2], r[3]], [r[4], r[5], r[6], r[7]], [r[8], r[9], r[10], r[11]]])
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
