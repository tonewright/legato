// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

use super::{Direction, Pose, Slot};
use legato_math::{Mat3, Vec3, add, cross, dot, mat_vec, norm, scale, sub, transpose};

// Match the shader's dimensionless cutoffs after normalizing the reference.
const MIN_DETERMINANT: f64 = 1e-6;
const MIN_AXIS_LENGTH: f64 = 1e-6;

type Pair = [Vec3; 2];

#[derive(Default, Clone, Copy, Debug)]
pub(super) struct Signal {
    pub(super) pose: Pair,
    pub(super) lag: Pair,
    pub(super) gate: f32,
    pub(super) valid: bool,
}

#[derive(Default, Clone, Debug)]
pub(super) struct History {
    pub(super) current: Signal,
    speed: f64,
}

// Normalize the determinant test across units. Inlining lets the direct
// scale path omit the unused inverse after checking for singularity.
#[inline]
pub(super) fn inverse(m: &Mat3) -> Option<Mat3> {
    // Reduce each row independently. The determinant rejects nonfinite inputs.
    let larger = |a: f64, b: f64| if a > b { a } else { b };
    let peak = m.map(|r| larger(larger(r[0].abs(), r[1].abs()), r[2].abs()));
    let peak = larger(larger(peak[0], peak[1]), peak[2]);
    if peak == 0. {
        return None;
    }
    // Identity and single-axis rotations already have unit peak.
    let [a, b, c] = if peak == 1. { *m } else { m.map(|r| scale(r, peak.recip())) };
    let bc = cross(b, c);
    let det = dot(a, bc);
    if !det.is_finite() || det.abs() <= MIN_DETERMINANT {
        return None;
    }
    let f = if peak == 1. { det.recip() } else { det.recip() / peak };
    Some(transpose(&[bc, cross(c, a), cross(a, b)].map(|v| scale(v, f))))
}

// A batch has immutable time constants. Variable frame intervals recompute
// the exact factors, while a steady clock can reuse both exponentials.
#[derive(Clone, Debug, Default)]
pub(super) struct Rates {
    dt: f64,
    decay: f64,
    alpha: f64,
}

impl Rates {
    fn update(&mut self, direction: &Direction, dt: f64) {
        if dt != self.dt {
            self.dt = dt;
            self.decay = direction.lag_seconds.map_or(0., |tau| (-dt / tau).exp());
            self.alpha = direction.activation.map_or(0., |g| -(-dt / g.seconds).exp_m1());
        }
    }
}

// Consecutive drivers can measure different bind directions through the
// same animated rows. Resolve those rows and time constants once per run.
#[derive(Clone, Debug)]
pub(super) struct Batch {
    range: std::ops::Range<usize>,
}
impl Batch {
    pub(super) fn plan(directions: &[Direction]) -> Vec<Self> {
        let mut start = 0;
        directions
            .chunk_by(|a, b| {
                a.reference == b.reference
                    && a.first.slot == b.first.slot
                    && a.second == b.second
                    && a.lag_seconds == b.lag_seconds
                    && a.activation == b.activation
            })
            .map(|group| {
                let range = start..start + group.len();
                start = range.end;
                Self { range }
            })
            .collect()
    }

    // Only the first bind direction may differ within a batch. Its validity
    // and both filtered histories remain local to each driver.
    #[inline]
    pub(super) fn sample<T: Slot>(
        &self,
        directions: &[Direction],
        history: &mut [History],
        pose: &Pose<'_, T>,
        rates: &mut Rates,
        frame: crate::soft::Transition,
    ) -> bool {
        let same = frame.same();
        let advance = frame.step == super::Step::Advanced;
        let dt = frame.seconds;
        let group = &directions[self.range.clone()];
        let states = &mut history[self.range.clone()];
        if same && states.iter().all(|h| h.current.valid) {
            return false;
        }
        let d = &group[0];
        let row = |slot: usize| pose.has(slot).then(|| pose.palette[slot].affine().m);
        let inputs = || {
            let reference = inverse(&row(d.reference)?)?;
            let first = row(d.first.slot)?;
            let second = match d.second {
                Some(a) => direction(&reference, &row(a.slot)?, a.bind)?,
                None => [0.; 3],
            };
            Some((reference, first, second))
        };
        let Some((reference, first, second)) = inputs() else {
            if !same {
                states.fill(History::default());
            }
            return false;
        };
        if advance {
            rates.update(d, dt);
        }
        let Rates { decay, alpha, .. } = *rates;
        let mut updated = false;
        for (driver, h) in group.iter().zip(states) {
            if same && h.current.valid {
                continue;
            }
            let Some(axis) = direction(&reference, &first, driver.first.bind) else {
                if !same {
                    *h = History::default();
                }
                continue;
            };
            updated = true;
            if !advance || !h.current.valid {
                h.current = Signal { pose: [axis, second], valid: true, ..Signal::default() };
                h.speed = 0.;
                continue;
            }
            let s = &mut h.current;
            let update = |i: usize, next, s: &mut Signal| {
                let change = sub(next, s.pose[i]);
                s.pose[i] = next;
                s.lag[i] = scale(add(s.lag[i], change), decay);
                if d.activation.is_some() { norm(change) } else { 0. }
            };
            let mut speed = update(0, axis, s);
            if d.second.is_some() {
                speed = 0.5 * (speed + update(1, second, s));
            }
            if let Some(g) = d.activation {
                h.speed += alpha * (speed / dt - h.speed);
                let z = ((h.speed - g.low) / (g.high - g.low)).clamp(0., 1.);
                s.gate = (z * z * (3. - 2. * z)) as f32;
            }
        }
        updated
    }
}

#[inline]
fn direction(reference: &Mat3, source: &Mat3, axis: Vec3) -> Option<Vec3> {
    let u = mat_vec(reference, mat_vec(source, axis));
    let n = norm(u);
    (n.is_finite() && n > MIN_AXIS_LENGTH).then(|| sub(scale(u, n.recip()), axis))
}

// Reject collapsed segments in scene units, as for a spring lever.
const MIN_SEGMENT_LENGTH: f64 = 1e-6;

impl super::BendSource {
    #[inline]
    fn response<T: Slot>(&self, pose: &Pose<'_, T>) -> Option<f64> {
        let [a, b, c] = self.points;
        if !self.points.iter().all(|p| pose.has(p.slot)) {
            return None;
        }
        let joint = pose.palette[b.slot].affine();
        let pivot = mat_vec(&joint.m, b.bind);
        let relative = |p: super::Point| {
            let row = pose.palette[p.slot].affine();
            // Cancel common travel before adding the smaller bind-space terms.
            let v = add(sub(row.t, joint.t), sub(mat_vec(&row.m, p.bind), pivot));
            let length = norm(v);
            (length.is_finite() && length > MIN_SEGMENT_LENGTH).then(|| scale(v, length.recip()))
        };
        // Both rays point away from the pivot, so a straight chain has dot -1.
        Some((self.cutoff + dot(relative(a)?, relative(c)?).clamp(-1., 1.)).max(0.))
    }

    pub(super) fn sample<T: Slot>(&self, history: &mut History, pose: &Pose<'_, T>, same: bool) -> bool {
        if same && history.current.valid {
            return false;
        }
        let value = self.response(pose);
        history.current.valid = value.is_some();
        history.current.pose[0][0] = value.unwrap_or_default();
        history.current.valid
    }
}
