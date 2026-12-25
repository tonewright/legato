// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! A shared CPU timeline with an explicit conversion for the GPU clock.
use std::time::Duration;

/// Elapsed microseconds from a caller-selected epoch. Supply the same value to both solvers.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub struct Timestamp(u64);

impl Timestamp {
    /// An exact tick count without a 32-bit rollover.
    pub const fn from_micros(micros: u64) -> Self {
        Self(micros)
    }

    /// Convert nonnegative finite seconds to the nearest microsecond, rejecting overflow.
    pub fn from_seconds(seconds: f64) -> Option<Self> {
        // The f64 representation of u64::MAX is the exclusive upper bound 2^64.
        let micros = (seconds * 1e6).round();
        (seconds >= 0.0 && micros < u64::MAX as f64).then_some(Self(micros as u64))
    }

    /// Round a duration to the nearest microsecond. A half microsecond rounds up.
    pub fn from_duration(elapsed: Duration) -> Option<Self> {
        u64::try_from((elapsed.as_nanos() + 500) / 1000).ok().map(Self)
    }

    /// Whole microseconds since the epoch.
    pub const fn as_micros(self) -> u64 {
        self.0
    }

    /// Low word for compute kernels. Clear GPU history on rewind or a full clock cycle between updates.
    pub const fn wrapping_micros(self) -> u32 {
        self.0 as u32
    }

    pub(crate) fn since(self, earlier: Self) -> Option<u64> {
        self.0.checked_sub(earlier.0).filter(|&us| us != 0)
    }
}
