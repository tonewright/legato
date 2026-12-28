// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Cached CPU results for one instant. Independent springs store their output.
//! Parented springs keep local motion so a changed ancestor can be reapplied.

use super::{
    Binding, Driven, Frame, FrameError, Moved, Pose, Slot,
    correction::{Correction, Response},
    definition::Plan,
    signal::History,
};
use crate::soft::{Integration, Soft, State, shown};
use legato_math::{Affine, IDENTITY3, mat_mul};

// Keep the identity shortcuts specific to the corrected display path.
impl Moved {
    #[inline]
    fn corrected(&self, skin: &Affine) -> Affine {
        Affine {
            m: if skin.m == IDENTITY3 { self.m } else { mat_mul(&self.m, &skin.m) },
            t: if skin.t == self.from { self.to } else { self.apply(skin.t) },
        }
    }

    #[inline]
    fn output(&self, skin: &Affine, additive: bool) -> Affine {
        let posed = self.corrected(skin);
        if additive { crate::soft::delta(&posed, skin) } else { posed }
    }
}

// A completed parent row cannot reconstruct a child's motion on a changed
// pose. Keep each spring's local transform for all parented groups.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Layout {
    Direct,
    Rows,
    Locals,
}

impl Layout {
    pub(super) fn integration(self) -> Integration {
        match self {
            Self::Direct => Integration::TrackTips,
            Self::Rows | Self::Locals => Integration::Simulate,
        }
    }

    pub(super) fn workspace_len(self, bones: usize) -> usize {
        match self {
            Self::Direct | Self::Rows => 0,
            Self::Locals => bones,
        }
    }

    pub(super) fn select(soft: &Soft, plan: &Plan) -> Self {
        let independent = !soft.has_parents();
        if independent && !soft.has_springs() {
            return Self::Direct;
        }
        if independent && plan.springs.len() == soft.bone_count() { Self::Rows } else { Self::Locals }
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct Cached<T> {
    input: Affine,
    output: T,
}

impl<T> Cached<T> {
    // All components must match. Compare the rows together so each group of
    // doubles can be checked in parallel without a chain of early exits.
    #[inline]
    fn matches(&self, p: &Affine) -> bool {
        let same = |a: super::Vec3, b: super::Vec3| (a[0] == b[0]) & (a[1] == b[1]) & (a[2] == b[2]);
        let input = &self.input;
        same(input.m[0], p.m[0]) & same(input.m[1], p.m[1]) & same(input.m[2], p.m[2]) & same(input.t, p.t)
    }
}

#[derive(Clone, Debug)]
pub(super) enum Sample {
    // Springless targets apply the correction on each read. Expand it once.
    Direct(Box<[Correction]>),
    // A compact response can rebuild any changed row without a second solve.
    Rows { responses: Box<[Response]>, rows: Box<[Option<Cached<Affine>>]> },
    Locals { responses: Box<[Response]>, locals: Box<[Option<Cached<Moved>>]> },
}

impl Sample {
    pub(super) fn new(rig: &Driven) -> Self {
        let bindings = rig.plan.bindings.len();
        let springs = rig.plan.springs.len();
        let responses = || vec![Response::default(); bindings].into_boxed_slice();
        match rig.layout {
            Layout::Direct => Self::Direct(vec![Correction::default(); bindings].into_boxed_slice()),
            Layout::Rows => Self::Rows { responses: responses(), rows: vec![None; springs].into_boxed_slice() },
            Layout::Locals => Self::Locals { responses: responses(), locals: vec![None; springs].into_boxed_slice() },
        }
    }

    pub(super) fn clear(&mut self) {
        match self {
            Self::Direct(corrections) => corrections.fill(Correction::default()),
            Self::Rows { responses, rows } => {
                responses.fill(Response::default());
                rows.fill(None);
            }
            Self::Locals { responses, locals } => {
                responses.fill(Response::default());
                locals.fill(None);
            }
        }
    }

    #[inline]
    pub(super) fn prepare<T: Slot>(&mut self, rig: &Driven, state: &State, signals: &[History], pose: &Pose<'_, T>) {
        let plan = &rig.plan;
        let sample = |b: &Binding| plan.mappings[b.mapping].sample(&signals[b.driver].current, b.gated);
        let fill = |responses: &mut [Response]| {
            for (binding, value) in plan.bindings.iter().zip(responses) {
                *value = sample(binding);
            }
        };
        match self {
            Self::Direct(corrections) => {
                for (b, c) in plan.bindings.iter().zip(corrections) {
                    *c = plan.mappings[b.mapping].correction(sample(b));
                }
            }
            Self::Rows { responses, rows } => {
                fill(responses);
                prepare_springs(rig, state, pose, responses, rows, |m, p, adds| m.output(p, adds));
            }
            Self::Locals { responses, locals } => {
                fill(responses);
                prepare_springs(rig, state, pose, responses, locals, |m, _, _| m);
            }
        }
    }

    #[inline]
    pub(super) fn write<T: Slot>(
        &self,
        rig: &Driven,
        state: &State,
        palette: &mut [T],
        frame: Frame,
        moved: &mut [Moved],
    ) -> Result<(), FrameError> {
        rig.soft.check_output(state, palette.len())?;
        let plan = &rig.plan;
        match self {
            Self::Direct(corrections) => rig.soft.write_independent(state, palette, frame, |k, b, p, _| {
                corrections[plan.indices[k]?.binding].direct(b, p)
            }),
            Self::Rows { responses, rows } => rig.soft.write_independent(state, palette, frame, |k, b, p, way| {
                if let Some(row) = &rows[k]
                    && row.matches(p)
                {
                    return Some(row.output);
                }
                let own = correction(plan, responses, plan.springs[k].binding).apply(b, p, way);
                Some(own.output(p, b.adds.is_some()))
            }),
            Self::Locals { responses, locals } => {
                rig.soft.write_local(state, palette, frame, moved, Moved::corrected, |k, b, p, way| {
                    let Some(index) = plan.indices[k] else { return shown(b, p, way) };
                    if let Some(slot) = index.local
                        && let Some(local) = &locals[slot]
                        && local.matches(p)
                    {
                        return local.output;
                    }
                    correction(plan, responses, index.binding).apply(b, p, way)
                })
            }
        }
        Ok(())
    }
}

#[inline]
fn correction(plan: &Plan, responses: &[Response], i: usize) -> Correction {
    plan.mappings[plan.bindings[i].mapping].correction(responses[i])
}

#[inline]
fn prepare_springs<T: Slot, R>(
    rig: &Driven,
    state: &State,
    pose: &Pose<'_, T>,
    responses: &[Response],
    cache: &mut [Option<Cached<R>>],
    finish: impl Fn(Moved, &Affine, bool) -> R,
) {
    for (target, entry) in rig.plan.springs.iter().zip(cache) {
        let k = target.bone;
        let b = &rig.soft.bones[k];
        // A late driver can change even a masked target. Invalidate its old row.
        *entry = pose.bone_row(k, b.slot).map(|input| {
            let motion = correction(&rig.plan, responses, target.binding).apply(b, &input, state.bones[k].way);
            Cached { input, output: finish(motion, &input, b.adds.is_some()) }
        });
    }
}
