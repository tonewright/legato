// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Four parallel lanes with SSE on x86-64 and scalar arithmetic elsewhere.

#[cfg(target_arch = "x86_64")]
use std::arch::x86_64::*;

#[cfg(target_arch = "x86_64")]
type Held = __m128;
#[cfg(not(target_arch = "x86_64"))]
type Held = [f32; 4];

/// Four numbers, each reckoned with the one in its place of another four.
#[derive(Clone, Copy, Debug)]
#[repr(transparent)]
pub struct Four(Held);

macro_rules! each {
    ($($trait:ident $call:ident $intrinsic:ident $op:tt;)*) => {$(
        impl std::ops::$trait for Four {
            type Output = Four;
            #[inline(always)]
            fn $call(self, by: Four) -> Four {
                #[cfg(target_arch = "x86_64")]
                return Four(unsafe { $intrinsic(self.0, by.0) });
                #[cfg(not(target_arch = "x86_64"))]
                Four(std::array::from_fn(|k| self.0[k] $op by.0[k]))
            }
        }
    )*};
}

each! {
    Add add _mm_add_ps +;
    Sub sub _mm_sub_ps -;
    Mul mul _mm_mul_ps *;
    Div div _mm_div_ps /;
}

impl Four {
    /// Zero in all four lanes.
    pub const ZERO: Four = Four::of([0.0; 4]);

    /// Load four lanes in array order.
    #[inline(always)]
    pub const fn of(each: [f32; 4]) -> Four {
        #[cfg(target_arch = "x86_64")]
        // SAFETY: both representations accept every 16-byte bit pattern.
        return Four(unsafe { std::mem::transmute::<[f32; 4], Held>(each) });
        #[cfg(not(target_arch = "x86_64"))]
        Four(each)
    }

    /// `one` in every place.
    #[inline(always)]
    pub const fn all(one: f32) -> Four {
        Four::of([one; 4])
    }

    /// Return the lanes in their original order.
    #[inline(always)]
    pub const fn each(self) -> [f32; 4] {
        #[cfg(target_arch = "x86_64")]
        // SAFETY: both representations accept every 16-byte bit pattern.
        return unsafe { std::mem::transmute::<Held, [f32; 4]>(self.0) };
        #[cfg(not(target_arch = "x86_64"))]
        self.0
    }

    /// Square root per lane. Negative inputs yield NaN.
    #[inline(always)]
    pub fn sqrt(self) -> Four {
        #[cfg(target_arch = "x86_64")]
        return Four(unsafe { _mm_sqrt_ps(self.0) });
        #[cfg(not(target_arch = "x86_64"))]
        Four(self.0.map(f32::sqrt))
    }

    /// The larger in each place; `by`'s where this one's is no number.
    #[inline(always)]
    pub fn max(self, by: Four) -> Four {
        #[cfg(target_arch = "x86_64")]
        return Four(unsafe { _mm_max_ps(self.0, by.0) });
        #[cfg(not(target_arch = "x86_64"))]
        Four(std::array::from_fn(|k| if self.0[k] > by.0[k] { self.0[k] } else { by.0[k] }))
    }

    /// Itself where `of` is over `least`, 0 elsewhere.
    #[inline(always)]
    pub fn over(self, of: Four, least: f32) -> Four {
        #[cfg(target_arch = "x86_64")]
        return Four(unsafe { _mm_and_ps(self.0, _mm_cmpgt_ps(of.0, Four::all(least).0)) });
        #[cfg(not(target_arch = "x86_64"))]
        Four(std::array::from_fn(|k| if of.0[k] > least { self.0[k] } else { 0.0 }))
    }

    /// A bit for each place, the first the lowest, set where this one's is at most `most`'s.
    #[inline(always)]
    pub fn below(self, most: Four) -> u32 {
        #[cfg(target_arch = "x86_64")]
        return unsafe { _mm_movemask_ps(_mm_cmple_ps(self.0, most.0)) } as u32;
        #[cfg(not(target_arch = "x86_64"))]
        (0..4).filter(|&k| self.0[k] <= most.0[k]).fold(0, |bits, k| bits | 1 << k)
    }

    /// The four added.
    #[inline(always)]
    pub fn sum(self) -> f32 {
        let [a, b, c, d] = self.each();
        a + b + c + d
    }
}

#[cfg(test)]
mod tests {
    use super::Four;

    #[test]
    fn four_numbers_are_reckoned_each_with_the_one_in_its_place() {
        let (a, b) = (Four::of([1.0, 4.0, 9.0, f32::NAN]), Four::of([2.0, -4.0, 3.0, 5.0]));
        assert_eq!(
            [
                (a + b).each()[..3].to_vec(),
                (a - b).each()[..3].to_vec(),
                (a * b).each()[..3].to_vec(),
                (a / b).each()[..3].to_vec()
            ],
            [[3.0, 0.0, 12.0], [-1.0, 8.0, 6.0], [2.0, -16.0, 27.0], [0.5, -1.0, 3.0]].map(|v| v.to_vec())
        );
        assert_eq!((a.max(b).each(), a.sqrt().each()[..3].to_vec()), ([2.0, 4.0, 9.0, 5.0], vec![1.0, 2.0, 3.0]));
        assert_eq!(
            (b.over(b, 2.0).each(), b.sum(), (Four::all(1.0) + Four::ZERO).each()),
            ([0.0, 0.0, 3.0, 5.0], 6.0, [1.0; 4])
        );
        assert_eq!((a.below(Four::of([1.0, 3.0, 10.0, 0.0])), b.below(a)), (0b0101, 0b0110));
    }
}
