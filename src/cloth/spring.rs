// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! A damped spring moved over a step as it moves in time: the closed form, so a step's length changes how often its
//! push is read and nothing else.

use legato_math::{Vec3, add, scale};

#[derive(Clone, Copy, Debug)]
pub(super) struct Spring {
    kept: f64,
    carried: f64,
    slowed: f64,
    back: f64,
    pushed: f64,
}

impl Spring {
    pub(super) fn over(omega: f64, damp: f64, time: f64) -> Spring {
        let (decay, square) = (damp * omega, omega * omega);
        let apart = square - decay * decay;
        let (even, odd) = if apart > 0.0 {
            let turn = apart.sqrt();
            let fades = (-decay * time).exp();
            (fades * (turn * time).cos(), fades * (turn * time).sin() / turn)
        } else {
            // Never `cosh` and `sinh`: a stiff bone damped hard overflows them where its swing has long faded.
            let split = (-apart).sqrt();
            let (slow, fast) = ((-(decay - split) * time).exp(), (-(decay + split) * time).exp());
            (
                0.5 * (slow + fast),
                if split * time > 1e-4 { 0.5 * (slow - fast) / split } else { time * (-decay * time).exp() },
            )
        };
        let kept = even + decay * odd;
        // One less nearly one keeps no digits, and a bone of no stiffness divides by nothing.
        let pushed = if omega * time > 1e-4 {
            (1.0 - kept) / square
        } else {
            0.5 * time * time * (1.0 - 2.0 / 3.0 * decay * time)
        };
        Spring { kept, carried: odd, slowed: even - decay * odd, back: square * odd, pushed }
    }

    pub(super) fn gains(&self) -> [f64; 5] {
        [self.kept, self.carried, self.slowed, self.back, self.pushed]
    }

    pub(super) fn moved(&self, off: Vec3, speed: Vec3, push: Vec3) -> (Vec3, Vec3) {
        let off_after = add(add(scale(off, self.kept), scale(speed, self.carried)), scale(push, self.pushed));
        (off_after, add(add(scale(speed, self.slowed), scale(off, -self.back)), scale(push, self.carried)))
    }
}

#[cfg(test)]
#[path = "spring_tests.rs"]
mod tests;
