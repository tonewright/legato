// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Damped springs that follow the animated tips of a skeleton. The response stiffens near the angular
//! limit. The optional GPU kernel reads the same definition through [`Soft::table`].

use crate::linear::{add, between, dot, mat_mul, mat_vec, norm, scale, sub, to_matrix, Affine, Mat3, Vec3, IDENTITY3};
use crate::slot::{Held, Slot};
use crate::{GpuError, Timestamp};

layout! {
    SOFT_BONES = 0;
    SOFT_GAP = 1;
    SOFT_JUMP = 2;
    SOFT_HEADER = 3;
    BONE_SLOT = 0;
    BONE_AFTER = 1;
    BONE_JOINT = 2;
    BONE_TIP = 5;
    BONE_DECAY = 8;
    BONE_BEAT = 9;
    BONE_LIMIT = 10;
    BONE_STRETCH = 11;
    BONE_ADDS = 12;
    SOFT_BONE_WORDS = 13;
    KEPT_WAY = 0;
    KEPT_SPEED = 3;
    KEPT_BEFORE = 6;
    KEPT_TIP = 9;
    KEPT_GOES = 12;
    KEPT_STOOD = 15;
    KEPT_TIME = 16;
    KEPT_WORDS = 17;
    SOFT_NONE = u32::MAX;
    MOST_BONES = 32;
    STEP_PARTS = 2;
}

/// A tip spring with a small-motion period and a smooth angular limit. Larger excursions stiffen the response.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Spring {
    /// Resist lengthwise impulses and bound the energy added by a sudden stop.
    pub directional: bool,
    /// Period of one small oscillation in seconds.
    pub swing: f64,
    /// Seconds for the small-motion envelope to decay to 5% of its initial amplitude.
    pub settle: f64,
    /// Maximum turn in radians, positive and at most π/2.
    pub limit: f64,
    /// Maximum fractional length change in `[0, 1)`. Zero keeps length fixed.
    pub stretch: f64,
}

/// A bone of the set at palette slot `slot`, at rest from `joint` to `tip`; `after`, the set's bone it is carried by;
/// one with no `spring` is only carried. One that `adds` leaves its slot's row and writes how far it swung it to the slot
/// it names, zero at rest.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bone {
    pub slot: u32,
    pub after: Option<u32>,
    pub joint: Vec3,
    pub tip: Vec3,
    pub spring: Option<Spring>,
    pub adds: Option<u32>,
}

/// Why bones cannot swing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unsoft {
    /// It is carried by itself or a bone after it.
    AfterLater { bone: usize },
    /// Its tip lies at its joint.
    NoTip { bone: usize },
    /// Its spring states a time that is none, a limit past a quarter turn, or a stretch of its whole length.
    NoSpring { bone: usize },
    /// A slot is reserved, written twice, or used for both input and additive output.
    Conflict { slot: u32 },
    /// The set is longer than [`MOST_BONES`].
    Long,
}

/// What a frame did to a set: swung it, stood it at its pose for being new, after a gap or after a jump, or left it, as
/// its frame was already stepped.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stepped {
    Swung,
    New,
    Gap,
    Jump,
    Still,
}

/// A set of bones ready to swing.
#[derive(Clone, Debug)]
pub struct Soft {
    bones: Vec<Made>,
    gap: u32,
    jump: f64,
}

#[derive(Clone, Copy, Debug)]
struct Made {
    directional: bool,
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

/// Motion history for one instance of a spring set.
#[derive(Clone, Debug)]
pub struct State {
    clock: Option<Clock>,
    bones: Vec<Moving>,
}

#[derive(Clone, Copy, Debug)]
enum Clock {
    Wrapping(u32),
    Monotonic(Timestamp),
}

impl Clock {
    fn elapsed(self, previous: Option<Self>) -> Option<u64> {
        match (self, previous) {
            (Self::Monotonic(now), Some(Self::Monotonic(was))) => now.since(was),
            (Self::Wrapping(now), Some(Self::Wrapping(was))) => {
                let elapsed = now.wrapping_sub(was);
                (elapsed != 0).then_some(u64::from(elapsed))
            }
            (_, None) => Some(0),
            _ => Some(u64::MAX),
        }
    }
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
}

/// Reusable parent transforms for large CPU sets. Allocate once per concurrent pose read.
#[derive(Clone, Debug, Default)]
pub struct PoseScratch(Vec<Moved>);

#[derive(Clone, Copy, Debug)]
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
/// The row of a bone that moves nothing it is weighed into.
pub const NOTHING: Affine = Affine { m: [[0.0; 3]; 3], t: [0.0; 3] };

impl Soft {
    /// Prepare up to [`MOST_BONES`] bones. Use [`Soft::new_cpu`] for larger sets.
    /// Supply positive finite reset thresholds in seconds (`gap`) and scene units (`jump`).
    pub fn new(bones: &[Bone], gap: f64, jump: f64) -> Result<Soft, Unsoft> {
        if bones.len() > MOST_BONES as usize {
            return Err(Unsoft::Long);
        }
        Self::new_cpu(bones, gap, jump)
    }

    /// Prepare a CPU set without a workgroup size limit. Parent indices and slot IDs remain 32-bit.
    pub fn new_cpu(bones: &[Bone], gap: f64, jump: f64) -> Result<Self, Unsoft> {
        let mut sources = std::collections::BTreeSet::new();
        let mut outputs = std::collections::BTreeSet::new();
        for b in bones {
            if b.adds.is_some() {
                sources.insert(b.slot);
            }
        }
        let make = |(bone, b): (usize, &Bone)| {
            if b.after.is_some_and(|a| a as usize >= bone) {
                return Err(Unsoft::AfterLater { bone });
            }
            let output = b.adds.unwrap_or(b.slot);
            if b.slot == SOFT_NONE || output == SOFT_NONE {
                return Err(Unsoft::Conflict { slot: SOFT_NONE });
            }
            if !outputs.insert(output) || sources.contains(&output) {
                return Err(Unsoft::Conflict { slot: output });
            }
            let long = norm(sub(b.tip, b.joint));
            if !long.is_finite() || long <= 1e-6 {
                return Err(Unsoft::NoTip { bone });
            }
            let sound = |s: &Spring| s.swing.is_finite() && s.swing > 0.0 && s.settle.is_finite() && s.settle > 0.0 && s.limit > 0.0 && s.limit <= std::f64::consts::FRAC_PI_2 && (0.0..1.0).contains(&s.stretch);
            if b.spring.as_ref().is_some_and(|s| !sound(s)) {
                return Err(Unsoft::NoSpring { bone });
            }
            let made = Made { directional: b.spring.is_some_and(|s| s.directional), slot: b.slot as usize, after: b.after.map(|a| a as usize), joint: b.joint, tip: b.tip, decay: 0.0, beat: 0.0, limit: 0.0, stretch: 0.0, adds: b.adds.map(|a| a as usize) };
            Ok(b.spring.map_or(made, |s| Made { decay: -LEFT.ln() / s.settle, beat: std::f64::consts::TAU / s.swing, limit: s.limit, stretch: s.stretch, ..made }))
        };
        Ok(Soft { bones: bones.iter().enumerate().map(make).collect::<Result<_, _>>()?, gap: (gap / MICRO) as u32, jump })
    }

    /// A state for it, at rest.
    pub fn state(&self) -> State {
        State { clock: None, bones: vec![Moving::default(); self.bones.len()] }
    }

    /// Advance from the animated palette at a wrapping microsecond timestamp. Supply root displacement in
    /// `travel` only if it is absent from the palette. Missing slots lose their motion history.
    pub fn step<T: Slot>(&self, palette: &[T], held: Held<'_>, travel: Vec3, state: &mut State, now: u32) -> Stepped {
        if self.slots().any(|slot| slot >= palette.len()) {
            return Stepped::Still;
        }
        self.step_by(|_, slot| held.has(slot).then(|| palette[slot].affine()), travel, state, Clock::Wrapping(now))
    }

    /// Advance at an absolute timestamp. Repeating or rewinding time leaves the instance untouched.
    pub fn step_at<T: Slot>(&self, palette: &[T], held: Held<'_>, travel: Vec3, state: &mut State, now: Timestamp) -> Stepped {
        if self.slots().any(|slot| slot >= palette.len()) {
            return Stepped::Still;
        }
        self.step_by(|_, slot| held.has(slot).then(|| palette[slot].affine()), travel, state, Clock::Monotonic(now))
    }

    /// As [`Soft::step`], by `rows`, its bones' own in the set's order.
    pub fn step_rows<T: Slot>(&self, rows: &[T], held: Held<'_>, travel: Vec3, state: &mut State, now: u32) -> Stepped {
        if rows.len() < self.bones.len() {
            return Stepped::Still;
        }
        self.step_by(|bone, slot| held.has(slot).then(|| rows[bone].affine()), travel, state, Clock::Wrapping(now))
    }

    /// Advance compact rows in definition order on the shared timeline.
    pub fn step_rows_at<T: Slot>(&self, rows: &[T], held: Held<'_>, travel: Vec3, state: &mut State, now: Timestamp) -> Stepped {
        if rows.len() < self.bones.len() {
            return Stepped::Still;
        }
        self.step_by(|bone, slot| held.has(slot).then(|| rows[bone].affine()), travel, state, Clock::Monotonic(now))
    }

    fn step_by(&self, row: impl Fn(usize, usize) -> Option<Affine>, travel: Vec3, state: &mut State, now: Clock) -> Stepped {
        let Some(elapsed) = now.elapsed(state.clock) else { return Stepped::Still };
        if state.bones.len() != self.bones.len() {
            return Stepped::Still;
        }
        let tips = || self.bones.iter().enumerate().map(|(k, b)| row(k, b.slot).map(|skin| skin.apply(b.tip)));
        let jumped = |tip: Option<Vec3>, h: &Moving| h.stood != Stood::Nothing && tip.is_some_and(|tip| norm(sub(tip, h.tip)) > self.jump);
        let done = match state.clock.is_some() {
            false => Stepped::New,
            true if elapsed > u64::from(self.gap) => Stepped::Gap,
            true if tips().zip(&state.bones).any(|(tip, h)| jumped(tip, h)) => Stepped::Jump,
            true => Stepped::Swung,
        };
        state.clock = Some(now);
        let seconds = elapsed as f64 * MICRO;
        for (k, (b, h)) in self.bones.iter().zip(&mut state.bones).enumerate() {
            let Some(skin) = row(k, b.slot) else {
                *h = Moving::default();
                continue;
            };
            let tip = skin.apply(b.tip);
            if done != Stepped::Swung || h.stood == Stood::Nothing {
                *h = Moving { tip, stood: Stood::Place, ..Moving::default() };
                continue;
            }
            let goes = scale(add(sub(tip, h.tip), travel), 1.0 / seconds);
            h.before = h.way;
            let bone = sub(tip, skin.apply(b.joint));
            let long = norm(bone);
            if h.stood == Stood::Motion && b.beat > 0.0 {
                let change = sub(goes, h.goes);
                h.speed = if b.directional && long > 0.0 {
                    driven(b, scale(bone, 1.0 / long), long, h, change)
                } else {
                    sub(h.speed, change)
                };
            }
            (h.way, h.speed) = swung(b, long, h.way, h.speed, seconds);
            (h.tip, h.goes, h.stood) = (tip, goes, Stood::Motion);
        }
        done
    }

    /// Its bones in `palette`, a frame's own, moved as `state` holds them at its last step, or the one before it where
    /// `earlier`; one whose slot `held` lacks is left, and hands on what carries it. The slot one adds to holds nothing
    /// where its own is not held.
    pub fn pose<T: Slot>(&self, palette: &mut [T], held: Held<'_>, state: &State, earlier: bool) {
        if self.bones.len() <= MOST_BONES as usize {
            let mut moved = [Moved::IDENTITY; MOST_BONES as usize];
            self.pose_into(palette, held, state, earlier, &mut moved);
        } else {
            self.pose_with_scratch(palette, held, state, earlier, &mut PoseScratch::default());
        }
    }

    /// Like [`Soft::pose`], reusing storage across calls for sets larger than the inline buffer.
    pub fn pose_with_scratch<T: Slot>(&self, palette: &mut [T], held: Held<'_>, state: &State, earlier: bool, scratch: &mut PoseScratch) {
        scratch.0.resize(self.bones.len(), Moved::IDENTITY);
        self.pose_into(palette, held, state, earlier, &mut scratch.0);
    }

    fn pose_into<T: Slot>(&self, palette: &mut [T], held: Held<'_>, state: &State, earlier: bool, moved: &mut [Moved]) {
        if self.slots().chain(self.adds()).any(|slot| slot >= palette.len()) || state.bones.len() != self.bones.len() {
            return;
        }
        for (k, (b, h)) in self.bones.iter().zip(&state.bones).enumerate() {
            if !held.has(b.slot) {
                moved[k] = b.after.map_or(Moved::IDENTITY, |a| moved[a]);
                b.adds.into_iter().for_each(|to| palette[to] = T::of(NOTHING));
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
                Some(to) => palette[to] = T::of(Affine { m: std::array::from_fn(|r| sub(swung.m[r], skin.m[r])), t: sub(swung.t, skin.t) }),
            }
        }
    }

    /// Whether a nonempty set fits one GPU workgroup.
    pub fn on_gpu(&self) -> bool {
        (1..=MOST_BONES as usize).contains(&self.bones.len())
    }

    /// The packed definition, or an empty vector if this set needs CPU evaluation.
    pub fn table(&self) -> Vec<u32> {
        self.try_table().unwrap_or_default()
    }

    /// Pack a nonempty set after validating the GPU workgroup limit.
    pub fn try_table(&self) -> Result<Vec<u32>, GpuError> {
        if self.bones.is_empty() {
            return Err(GpuError::Empty);
        }
        if !self.on_gpu() {
            return Err(GpuError::Bones);
        }
        let bits = |x: f64| (x as f32).to_bits();
        let mut words = vec![self.bones.len() as u32, self.gap, bits(self.jump)];
        for b in &self.bones {
            words.extend([b.slot as u32, b.after.map_or(SOFT_NONE, |a| a as u32)]);
            // Frequency is positive for every spring. Its sign carries the choice to soft_step.hlsli.
            let beat = if b.directional { -b.beat } else { b.beat };
            words.extend(b.joint.iter().chain(&b.tip).chain(&[b.decay, beat, b.limit, b.stretch]).map(|&x| bits(x)));
            words.push(b.adds.map_or(SOFT_NONE, |a| a as u32));
        }
        Ok(words)
    }

    /// The palette slot of each of its bones, in order.
    pub fn slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.bones.iter().map(|b| b.slot)
    }

    /// The slots its bones add to, in order.
    pub fn adds(&self) -> impl Iterator<Item = usize> + '_ {
        self.bones.iter().filter_map(|b| b.adds)
    }

    /// GPU state size per instance in 32-bit words. Initialize the range to zero.
    pub fn state_words(&self) -> u32 {
        if self.on_gpu() { self.bones.len() as u32 * KEPT_WORDS } else { 0 }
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
    if b.beat == 0.0 || long.is_nan() || long <= 0.0 {
        return Moved { m: IDENTITY3, from, to: from };
    }
    let along = scale(bone, 1.0 / long);
    let far = dot(way, along);
    let aside = sub(way, scale(along, far));
    let off = norm(aside);
    let turn = if off > 1e-9 * long { b.limit * (off / long / b.limit).tanh() } else { 0.0 };
    let toward = if turn > 0.0 { add(scale(along, turn.cos()), scale(aside, turn.sin() / off)) } else { along };
    let size = if b.stretch > 0.0 { 1.0 + b.stretch * (far / long / b.stretch).tanh() } else { 1.0 };
    let thin = 1.0 / size.sqrt();
    let grown = std::array::from_fn(|r| std::array::from_fn(|c| (size - thin) * along[r] * along[c] + if r == c { thin } else { 0.0 }));
    Moved { m: mat_mul(&to_matrix(between(along, toward)), &grown), from, to: from }
}

#[cfg(test)]
#[path = "soft_tests.rs"]
mod tests;
