// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Damped springs that follow the animated tips of a skeleton. The response stiffens near the angular
//! limit. The optional GPU kernel reads the same definition through [`Soft::prepare_gpu`].

use crate::gpu::{
    GpuError, Kernel, Prepared, float_word, slot_word,
    soft::{KEPT_WORDS, MOST_BONES, SOFT_NONE, STEP_PARTS},
};
use crate::{Frame, FrameError, Identity, Limits, Pose, Slot, Step, Timestamp};
use legato_math::{Affine, IDENTITY3, Mat3, Vec3, add, between, dot, mat_mul, mat_vec, norm, scale, sub, to_matrix};

/// Inputs borrowed only while building a spring definition.
#[derive(Clone, Copy, Debug)]
pub struct Config<'a> {
    /// Spring bones in parent-first order.
    pub bones: &'a [Bone],
    /// Time and distance thresholds for resetting history.
    pub limits: Limits,
}

/// How a change in animated tip velocity excites the spring.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpringResponse {
    /// Apply the full change in velocity.
    Classic,
    /// Reduce lengthwise impulses and soften large impacts.
    Directional,
}

/// A tip spring with a small-motion period and a smooth angular limit. Larger excursions stiffen the response.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spring {
    /// Response to a velocity change.
    pub response: SpringResponse,
    /// Period of one small oscillation in seconds.
    pub swing: f64,
    /// Seconds for the small-motion envelope to decay to 5% of its initial amplitude.
    pub settle: f64,
    /// Maximum turn in radians, positive and at most π/2.
    pub limit: f64,
    /// Maximum fractional length change in `[0, 1)`. Zero keeps length fixed.
    pub stretch: f64,
}

/// A spring bone and its palette mapping. Set `adds` to write a delta to a separate slot.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bone {
    /// Animated palette index for this bone.
    pub slot: usize,
    /// Parent index in the bone slice, or None for an independent root.
    pub after: Option<usize>,
    /// Bind-space pivot in scene units.
    pub joint: Vec3,
    /// Bind-space endpoint in scene units.
    pub tip: Vec3,
    /// Local response. None inherits parent motion only.
    pub spring: Option<Spring>,
    /// Optional destination for an additive delta. Leaves the source row intact.
    pub adds: Option<usize>,
}

/// Errors returned by [`Soft::new`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConfigError {
    /// The parent index must precede the child.
    AfterLater {
        /// Zero-based index in the bone slice.
        bone: usize,
    },
    /// The rest length is nonfinite or at most 0.000001 scene units.
    NoTip {
        /// Zero-based index in the bone slice.
        bone: usize,
    },
    /// Invalid period, settling time, angle limit or stretch fraction.
    NoSpring {
        /// Zero-based index in the bone slice.
        bone: usize,
    },
    /// A slot is written twice, or used for both input and additive output.
    Conflict {
        /// Conflicting palette index.
        slot: usize,
    },
    /// The gap or jump threshold is outside the supported range.
    InvalidLimits,
}

/// An immutable set of spring bones.
#[derive(Clone, Debug)]
pub struct Soft {
    id: Identity,
    bones: Vec<Made>,
    gap: u64,
    jump: f64,
}

#[derive(Clone, Copy, Debug)]
struct Made {
    influence: f32,
    response: SpringResponse,
    slot: usize,
    after: Option<usize>,
    joint: Vec3,
    tip: Vec3,
    decay: f64,
    beat: f64,
    limit: f64,
    stretch: f64,
    adds: Option<usize>,
}

/// Reusable parent transforms for one evaluation at a time. Contains no simulation history.
#[derive(Debug)]
pub struct Workspace {
    moved: Vec<Moved>,
}

/// Motion history for one instance of a spring set.
#[derive(Clone, Debug)]
pub struct State {
    id: Identity,
    time: Option<Timestamp>,
    bones: Vec<Moving>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Stood {
    #[default]
    Nothing,
    Place,
    Motion,
}

#[derive(Clone, Copy, Debug, Default)]
struct Moving {
    way: Vec3,
    speed: Vec3,
    before: Vec3,
    tip: Vec3,
    goes: Vec3,
    stood: Stood,
    missing: bool,
    was_missing: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Moved {
    m: Mat3,
    from: Vec3,
    to: Vec3,
}

impl Moved {
    const IDENTITY: Self = Self { m: IDENTITY3, from: [0.0; 3], to: [0.0; 3] };

    fn apply(&self, p: Vec3) -> Vec3 {
        add(self.to, mat_vec(&self.m, sub(p, self.from)))
    }
}

const MICRO: f64 = 1e-6;
const LEFT: f64 = 0.05;
/// Zero transform delta for an inactive additive output.
const NOTHING: Affine = Affine { m: [[0.0; 3]; 3], t: [0.0; 3] };

impl Soft {
    /// Validate and own a spring definition. Only GPU preparation has a workgroup size limit.
    pub fn new(config: Config<'_>) -> Result<Self, ConfigError> {
        let Config { bones, limits } = config;
        let Limits { gap, jump } = limits;
        if !limits.valid() {
            return Err(ConfigError::InvalidLimits);
        }
        let mut sources = std::collections::BTreeSet::new();
        let mut outputs = std::collections::BTreeSet::new();
        for b in bones {
            if b.adds.is_some() {
                sources.insert(b.slot);
            }
        }
        let make = |(bone, b): (usize, &Bone)| {
            if b.after.is_some_and(|a| a >= bone) {
                return Err(ConfigError::AfterLater { bone });
            }
            let output = b.adds.unwrap_or(b.slot);
            if !outputs.insert(output) || sources.contains(&output) {
                return Err(ConfigError::Conflict { slot: output });
            }
            let long = norm(sub(b.tip, b.joint));
            if !long.is_finite() || long <= 1e-6 {
                return Err(ConfigError::NoTip { bone });
            }
            let sound = |s: &Spring| {
                s.swing.is_finite()
                    && s.swing > 0.0
                    && (std::f64::consts::TAU / s.swing).powi(2).is_finite()
                    && s.settle.is_finite()
                    && s.settle > 0.0
                    && (-LEFT.ln() / s.settle).powi(2).is_finite()
                    && s.limit > 0.0
                    && s.limit <= std::f64::consts::FRAC_PI_2
                    && (0.0..1.0).contains(&s.stretch)
            };
            if b.spring.as_ref().is_some_and(|s| !sound(s)) {
                return Err(ConfigError::NoSpring { bone });
            }
            let made = Made {
                influence: 1.0,
                response: b.spring.map_or(SpringResponse::Classic, |s| s.response),
                slot: b.slot,
                after: b.after,
                joint: b.joint,
                tip: b.tip,
                decay: 0.0,
                beat: 0.0,
                limit: 0.0,
                stretch: 0.0,
                adds: b.adds,
            };
            Ok(b.spring.map_or(made, |s| Made {
                decay: -LEFT.ln() / s.settle,
                beat: std::f64::consts::TAU / s.swing,
                limit: s.limit,
                stretch: s.stretch,
                ..made
            }))
        };
        Ok(Soft {
            id: Identity::default(),
            bones: bones.iter().enumerate().map(make).collect::<Result<_, _>>()?,
            gap: Timestamp::from_seconds(gap).ok_or(ConfigError::InvalidLimits)?.as_micros(),
            jump,
        })
    }

    /// Allocate independent simulation history for this definition.
    pub fn create_state(&self) -> State {
        State { id: self.id.clone(), time: None, bones: vec![Moving::default(); self.bones.len()] }
    }

    /// Advance once per instant. A repeated sample can initialize missing rows without integrating again.
    pub fn step<T: Slot>(&self, state: &mut State, pose: Pose<'_, T>, now: Timestamp) -> Result<Step, FrameError> {
        self.id.check(&state.id)?;
        if pose.colliders.is_some() {
            return Err(FrameError::UnsupportedPose);
        }
        if let Some(rows) = pose.rows {
            if rows.len() < self.bones.len() {
                return Err(FrameError::MissingRows);
            }
        } else if let Some(slot) = self.input_slots().find(|&slot| slot >= pose.palette.len()) {
            return Err(FrameError::MissingSlot(slot));
        }
        let travel = pose.travel;
        if !travel.into_iter().all(f64::is_finite) {
            return Err(FrameError::InvalidTravel);
        }
        let row = |index: usize, slot: usize| {
            pose.has(slot).then(|| match pose.rows {
                Some(rows) => rows[index].affine(),
                None => pose.palette[slot].affine(),
            })
        };
        if state.time == Some(now) {
            let mut result = Step::Unchanged;
            for (index, (bone, history)) in self.bones.iter().zip(&mut state.bones).enumerate() {
                if history.missing
                    && let Some(skin) = row(index, bone.slot)
                {
                    history.tip = skin.apply(bone.tip);
                    history.stood = Stood::Place;
                    history.missing = false;
                    result = Step::Filled;
                }
            }
            return Ok(result);
        }
        let elapsed = match state.time {
            None => 0,
            Some(old) => match now.since(old) {
                Some(us) => us,
                None => return Ok(Step::Unchanged),
            },
        };
        let tips = || self.bones.iter().enumerate().map(|(k, b)| row(k, b.slot).map(|skin| skin.apply(b.tip)));
        let jumped = |tip: Option<Vec3>, h: &Moving| {
            h.stood != Stood::Nothing && tip.is_some_and(|tip| norm(add(sub(tip, h.tip), travel)) > self.jump)
        };
        let done = match state.time.is_some() {
            false => Step::New,
            true if elapsed > self.gap => Step::Gap,
            true if tips().zip(&state.bones).any(|(tip, h)| jumped(tip, h)) => Step::Jump,
            true => Step::Advanced,
        };
        state.time = Some(now);
        let seconds = elapsed as f64 * MICRO;
        for (k, (b, h)) in self.bones.iter().zip(&mut state.bones).enumerate() {
            let Some(skin) = row(k, b.slot) else {
                *h = Moving {
                    missing: true,
                    was_missing: done != Step::Advanced || h.missing,
                    before: if done == Step::Advanced { h.way } else { [0.0; 3] },
                    ..Moving::default()
                };
                continue;
            };
            let tip = skin.apply(b.tip);
            if done != Step::Advanced || h.stood == Stood::Nothing {
                *h = Moving {
                    tip,
                    stood: Stood::Place,
                    was_missing: done == Step::Advanced && h.missing,
                    ..Moving::default()
                };
                continue;
            }
            let goes = scale(add(sub(tip, h.tip), travel), 1.0 / seconds);
            h.was_missing = false;
            h.before = h.way;
            let bone = sub(tip, skin.apply(b.joint));
            let long = norm(bone);
            if h.stood == Stood::Motion && b.beat > 0.0 {
                let change = sub(goes, h.goes);
                h.speed = if b.response == SpringResponse::Directional && long > 0.0 {
                    driven(b, scale(bone, 1.0 / long), long, h, change)
                } else {
                    sub(h.speed, change)
                };
            }
            (h.way, h.speed) = swung(b, long, h.way, h.speed, seconds);
            (h.tip, h.goes, h.stood) = (tip, goes, Stood::Motion);
        }
        Ok(done)
    }

    /// Apply the requested history to the matching animated pose. Additive destinations receive deltas.
    pub fn evaluate<T: Slot>(&self, state: &State, palette: &mut [T], frame: Frame) -> Result<(), FrameError> {
        const INLINE: usize = 32;
        if self.bone_count() <= INLINE {
            self.write(state, palette, frame, &mut [Moved::IDENTITY; INLINE])
        } else {
            self.evaluate_with_workspace(state, palette, frame, &mut self.create_workspace())
        }
    }

    /// Allocate once per worker when evaluating a large definition repeatedly.
    pub fn create_workspace(&self) -> Workspace {
        Workspace { moved: vec![Moved::IDENTITY; self.bone_count()] }
    }

    /// Reuse storage across definitions. Only a larger definition can require growth.
    pub fn evaluate_with_workspace<T: Slot>(
        &self,
        state: &State,
        palette: &mut [T],
        frame: Frame,
        workspace: &mut Workspace,
    ) -> Result<(), FrameError> {
        if workspace.moved.len() < self.bone_count() {
            workspace.moved.resize(self.bone_count(), Moved::IDENTITY);
        }
        self.write(state, palette, frame, &mut workspace.moved)
    }

    fn write<T: Slot>(
        &self,
        state: &State,
        palette: &mut [T],
        frame: Frame,
        moved: &mut [Moved],
    ) -> Result<(), FrameError> {
        self.id.check(&state.id)?;
        if let Some(slot) = self.input_slots().chain(self.additive_slots()).find(|&slot| slot >= palette.len()) {
            return Err(FrameError::MissingSlot(slot));
        }
        let earlier = frame == Frame::Previous;
        for (k, (b, h)) in self.bones.iter().zip(&state.bones).enumerate() {
            let missing = if earlier { h.was_missing } else { h.missing };
            if missing {
                moved[k] = b.after.map_or(Moved::IDENTITY, |a| moved[a]);
                b.adds.into_iter().for_each(|to| palette[to] = T::of(NOTHING));
                continue;
            }
            if b.influence == 0.0 && b.after.is_none_or(|a| moved[a] == Moved::IDENTITY) {
                moved[k] = Moved::IDENTITY;
                if let Some(to) = b.adds {
                    palette[to] = T::of(NOTHING);
                }
                continue;
            }
            let skin = palette[b.slot].affine();
            let own = shown(b, &skin, if earlier { h.before } else { h.way });
            moved[k] = match b.after {
                Some(a) => Moved { m: mat_mul(&moved[a].m, &own.m), from: own.from, to: moved[a].apply(own.to) },
                None => own,
            };
            let swung = Affine { m: mat_mul(&moved[k].m, &skin.m), t: moved[k].apply(skin.t) };
            match b.adds {
                None => palette[b.slot] = T::of(swung),
                Some(to) => {
                    palette[to] = T::of(Affine {
                        m: std::array::from_fn(|r| sub(swung.m[r], skin.m[r])),
                        t: sub(swung.t, skin.t),
                    })
                }
            }
        }
        Ok(())
    }

    /// Set display influence in definition order. Each weight must be finite and in [0, 1].
    /// Returns a new definition requiring fresh state, or None for invalid input.
    pub fn with_influence(mut self, weights: &[f32]) -> Option<Self> {
        if weights.len() != self.bones.len() || !weights.iter().all(|w| (0.0..=1.0).contains(w)) {
            return None;
        }
        for (i, &weight) in weights.iter().enumerate() {
            let b = &self.bones[i];
            let passive = b.beat == 0.0 && b.after.is_some_and(|p| self.bones[p].influence == 0.0);
            self.bones[i].influence = if passive { 0.0 } else { weight };
        }
        self.id = Identity::default();
        Some(self)
    }

    /// Prepare one workgroup and its per-instance state requirements.
    pub fn prepare_gpu(&self) -> Result<Prepared, GpuError> {
        if self.bones.is_empty() {
            return Err(GpuError::Empty);
        }
        if self.bones.len() > MOST_BONES as usize {
            return Err(GpuError::Bones);
        }
        let gap = u32::try_from(self.gap).map_err(|_| GpuError::Gap)?;
        let mut words = vec![self.bones.len() as u32, gap, float_word(self.jump)?];
        for b in &self.bones {
            words.extend([slot_word(b.slot)?, b.after.map_or(SOFT_NONE, |a| a as u32)]);
            // Frequency is positive for every spring. Its sign carries the choice to soft_step.hlsli.
            let beat = if b.response == SpringResponse::Directional { -b.beat } else { b.beat };
            for &value in b.joint.iter().chain(&b.tip).chain(&[b.decay, beat, b.limit, b.stretch]) {
                words.push(float_word(value)?);
            }
            words.push(b.adds.map(slot_word).transpose()?.unwrap_or(SOFT_NONE));
            words.push(b.influence.to_bits());
        }
        if !crate::gpu::soft::holds(&words, u32::MAX) {
            return Err(GpuError::Number);
        }
        Ok(Prepared { kernel: Kernel::Soft, words, state_words: self.bones.len() as u32 * KEPT_WORDS })
    }

    /// Number of compact input rows.
    pub fn bone_count(&self) -> usize {
        self.bones.len()
    }

    /// Source slots in definition order, including repeated additive sources.
    pub fn input_slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.bones.iter().map(|b| b.slot)
    }

    /// Actual write destinations in definition order.
    pub fn output_slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.bones.iter().map(|b| b.adds.unwrap_or(b.slot))
    }

    /// Destinations that receive deltas instead of complete transforms.
    pub fn additive_slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.bones.iter().filter_map(|b| b.adds)
    }

    /// Full palette length including additive destinations. None on index overflow.
    pub fn required_slots(&self) -> Option<usize> {
        crate::palette_size(self.input_slots().chain(self.additive_slots()))
    }
}

fn strain(b: &Made, long: f64, way: Vec3) -> f64 {
    if long > 0.0 { dot(way, way) / (long * b.limit).powi(2) } else { 0.0 }
}

// Keep transverse inertia. Take half the impulse along a stretching bone, none on a rigid length.
// In the energy measure of swung, allow a free excursion of 1.5 radii (tanh(1.5) shows 90.5%).
// Limit the incoming speed only, so the position stays continuous and a reversal can still unload it.
fn driven(b: &Made, along: Vec3, long: f64, h: &Moving, change: Vec3) -> Vec3 {
    let resist = if b.stretch > 0.0 { 0.5 } else { 1.0 };
    let speed = add(sub(h.speed, change), scale(along, resist * dot(change, along)));
    let shift = scale(h.way, b.decay);
    let u = add(speed, shift);
    let radius = b.limit * long;
    let potential = dot(h.way, h.way) * (1.0 + 0.5 * strain(b, long, h.way));
    let peak = (1.5 * radius).powi(2) * (1.0 + 0.5 * 1.5 * 1.5);
    let budget = b.beat * b.beat * (peak - potential).max(0.0);
    let kinetic = dot(u, u);
    // Ease only new energy above half the budget. Reapplying the curve to free motion would tax every frame.
    let before = add(h.speed, shift);
    let start = (0.5 * budget).max(dot(before, before));
    if kinetic > start {
        let room = (budget - start).max(0.0);
        let extra = kinetic - start;
        let kept = start + room * (extra / (room + extra));
        sub(scale(u, (kept / kinetic).sqrt()), shift)
    } else {
        speed
    }
}

// A stiffness taken at one place of a step can feed a short swing without end at a low frame rate, so no part of a
// step ends with more than a damped spring keeps.
fn swung(b: &Made, long: f64, mut way: Vec3, mut speed: Vec3, seconds: f64) -> (Vec3, Vec3) {
    if b.beat == 0.0 {
        return ([0.0; 3], [0.0; 3]);
    }
    let part = seconds / f64::from(STEP_PARTS);
    let kept = (-2.0 * b.decay * part).exp();
    let holds = |way: Vec3, speed: Vec3| {
        let u = add(speed, scale(way, b.decay));
        dot(u, u) + b.beat * b.beat * dot(way, way) * (1.0 + 0.5 * strain(b, long, way))
    };
    for _ in 0..STEP_PARTS {
        let most = holds(way, speed) * kept;
        let (midway, _) = turned(b, strain(b, long, way), way, speed, 0.5 * part);
        (way, speed) = turned(b, strain(b, long, midway), way, speed, part);
        let now = holds(way, speed);
        if now > most {
            let keeps = (most / now).sqrt();
            (way, speed) = (scale(way, keeps), scale(speed, keeps));
        }
    }
    (way, speed)
}

fn turned(b: &Made, strain: f64, way: Vec3, speed: Vec3, seconds: f64) -> (Vec3, Vec3) {
    let stiff = (1.0 + strain).sqrt();
    let (decay, beat) = (b.decay * stiff, b.beat * stiff);
    let left = (-decay * seconds).exp();
    let (sin, cos) = (beat * seconds).sin_cos();
    let (c, s, pull) = (left * cos, left * sin / beat, decay * decay + beat * beat);
    (add(scale(way, c + decay * s), scale(speed, s)), sub(scale(speed, c - decay * s), scale(way, pull * s)))
}

fn shown(b: &Made, skin: &Affine, way: Vec3) -> Moved {
    let from = skin.apply(b.joint);
    let bone = sub(skin.apply(b.tip), from);
    let long = norm(bone);
    if b.influence == 0.0 || b.beat == 0.0 || long.is_nan() || long <= 0.0 {
        return Moved { m: IDENTITY3, from, to: from };
    }
    let along = scale(bone, 1.0 / long);
    let far = dot(way, along);
    let aside = sub(way, scale(along, far));
    let off = norm(aside);
    let turn = if off > 1e-9 * long { f64::from(b.influence) * b.limit * (off / long / b.limit).tanh() } else { 0.0 };
    let toward = if turn > 0.0 { add(scale(along, turn.cos()), scale(aside, turn.sin() / off)) } else { along };
    let size =
        if b.stretch > 0.0 { 1.0 + f64::from(b.influence) * b.stretch * (far / long / b.stretch).tanh() } else { 1.0 };
    let thin = 1.0 / size.sqrt();
    let grown = std::array::from_fn(|r| {
        std::array::from_fn(|c| (size - thin) * along[r] * along[c] + if r == c { thin } else { 0.0 })
    });
    Moved { m: mat_mul(&to_matrix(between(along, toward)), &grown), from, to: from }
}

#[cfg(test)]
#[path = "soft_tests.rs"]
mod tests;
