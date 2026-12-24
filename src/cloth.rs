// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Chains of driven bones swinging as cloth across the frames a body is drawn in: each bone's tip pulled toward where
//! its driver puts it, swung by gravity, kept within a cone and pushed out of capsules, advanced once a frame, in ticks
//! of one length down to 30 frames a second, over a state the body keeps and read by every draw of it.

use crate::linear::{add, between, cross, dot, from_matrix, lerp, mat_mul, mat_vec, norm, on_segment, scale, sub, to_matrix, turning, unit, Affine, Mat3, Vec3, IDENTITY3};
use crate::slot::Slot;

pub mod fit;
mod laid;
mod ring;
mod spring;
pub mod table;

use laid::Laid;
use spring::Spring;

/// How one bone swings: pulled back at `stiff` hertz with `damp` of critical damping, kept within `cone` radians of
/// where its driver points it; `tip`, its end at rest, stated only where no cloth bone hangs from it; `ring`, on a
/// chain's first bone, the chains it swings beside.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Swing {
    pub stiff: f64,
    pub damp: f64,
    pub cone: f64,
    pub tip: Option<Vec3>,
    pub ring: Option<Ring>,
}

/// Chains that hang around one thing and swing as one: `id` tells it from another
/// ring of the cloth.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ring {
    pub id: u32,
}

/// A capsule cloth is pushed out of: the segment from `from` to `to` at rest on palette slot `slot`, `radius` around it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Capsule {
    pub slot: usize,
    pub from: Vec3,
    pub to: Vec3,
    pub radius: f64,
}

/// A leg cloth hangs around: palette slots `slots`, the thigh and the calf, the hip, the knee and the ankle `at` rest,
/// and how far cloth stays from the line through them at the hip, half down the thigh, the knee, half down the calf and
/// the ankle.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Leg {
    pub slots: [usize; 2],
    pub at: [Vec3; 3],
    pub radii: [f64; 5],
}

/// What resets a cloth: more than `gap` seconds between frames, or a chain's root moving more than `jump` in one.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limits {
    pub gap: f64,
    pub jump: f64,
}

/// The gap where nothing states one, in seconds: three frames at 30 a second.
pub const GAP: f64 = 0.1;

/// The longest gap a cloth takes, in seconds; one stated longer is this, as a kept swing's place is handed on past it.
pub const LONGEST_GAP: f64 = 0.25;

/// The jump where nothing states one, in metres: faster in one frame than any root a caller animates in its own frame.
pub const JUMP: f64 = 1.0;

/// Gravity's acceleration in a coordinate system whose up is `up` and whose unit is `metres` long, in its units a second
/// squared.
pub fn gravity(up: [f32; 3], metres: f32) -> Vec3 {
    let pull = 9.80665 / f64::from(metres);
    up.map(|u| -f64::from(u) * pull)
}

/// One bone of a chain, at palette slot `slot`, its joint at rest `joint`; `after`, the chain's bone it hangs from.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hung {
    pub slot: usize,
    pub after: Option<usize>,
    pub joint: Vec3,
    pub swing: Swing,
}

/// Why chains cannot swing.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Unswung {
    AfterLater { bone: usize },
    NoTip { bone: usize },
    TipInside { bone: usize },
    Branch { bone: usize },
    OnCloth { capsule: usize },
    /// A cloth bone shares an output slot with a preceding bone.
    Duplicate { bone: usize },
    Long,
}

impl Unswung {
    /// The bone it names, by its place among those `Cloth::new` was given.
    pub fn bone(&self) -> Option<usize> {
        match *self {
            Unswung::AfterLater { bone } | Unswung::NoTip { bone } | Unswung::TipInside { bone } | Unswung::Branch { bone } | Unswung::Duplicate { bone } => Some(bone),
            Unswung::OnCloth { .. } | Unswung::Long => None,
        }
    }
}

impl std::fmt::Display for Unswung {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match *self {
            Unswung::AfterLater { bone } => write!(f, "cloth bone {bone} hangs from a cloth bone after it"),
            Unswung::NoTip { bone } => write!(f, "cloth bone {bone} ends nowhere: no cloth bone hangs from it, and it states no tip away from its joint"),
            Unswung::TipInside { bone } => write!(f, "cloth bone {bone} states a tip, and a cloth bone hangs from it"),
            Unswung::Branch { bone } => write!(f, "two cloth bones hang from cloth bone {bone}"),
            Unswung::OnCloth { capsule } => write!(f, "capsule {capsule} rides a cloth bone"),
            Unswung::Duplicate { bone } => write!(f, "cloth bone {bone} writes a slot already in use"),
            Unswung::Long => write!(f, "it swings more than {BONES} bones"),
        }
    }
}

/// What a frame did to a cloth: swung it, stood it where its drivers put it for being new, after a gap or after a jump,
/// or left it, being no later than its last.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Advanced {
    Swung,
    New,
    Gap,
    Jump,
    Still,
}

/// Chains of bones that swing, ready to run over a palette its driven bones are already in.
#[derive(Clone, Debug)]
pub struct Cloth {
    bones: Vec<Bone>,
    capsules: Vec<Capsule>,
    gravity: Vec3,
    limits: Limits,
    rows: Vec<Vec<u32>>,
    springs: Vec<Spring>,
    laid: Option<Laid>,
}

#[derive(Clone, Copy, Debug)]
struct Bone {
    slot: usize,
    after: Option<usize>,
    carries: bool,
    root: usize,
    joint: Vec3,
    tip: Vec3,
    length: f64,
    omega: f64,
    damp: f64,
    cone: (f64, f64),
}

/// What a body's cloth remembers between frames: its last tick, how far behind its last frame that lies, how that frame
/// posed it, and its last two frames' tips, each in its chain root's frame.
#[derive(Clone, Debug)]
pub struct State {
    time: Option<f64>,
    owed: f64,
    held: [Vec<Vec3>; 2],
    laid: [bool; 2],
    tips: Vec<Vec3>,
    speeds: Vec<Vec3>,
    shares: Vec<Vec3>,
    aims: Vec<Vec3>,
    targets: Vec<Vec3>,
    turns: Vec<Mat3>,
    was: Posed,
    room: Room,
    drapes: bool,
}

impl State {
    /// Enable or disable the final drape pass over the configured legs for this instance.
    pub fn set_drapes(&mut self, enabled: bool) {
        self.drapes = enabled;
    }
}

#[derive(Clone, Debug, Default)]
struct Posed {
    joints: Vec<Vec3>,
    aims: Vec<Vec3>,
    pulls: Vec<Vec3>,
    capsules: Vec<(Vec3, Vec3, f64)>,
}

#[derive(Clone, Debug, Default)]
struct Room {
    now: Posed,
    skins: Vec<Affine>,
    capsules: Vec<(Vec3, Vec3, f64)>,
    springs: Vec<Spring>,
    shown: Vec<Vec3>,
    laid: laid::Room,
}

// A step's length is part of how a ring swings: a share moves its tips off their bones' length, and the next step puts
// them back as a spring whose stiffness goes by the step squared. So it is a time's, never a share of
// a frame's.
const TICK: f64 = 1.0 / 120.0;
// A slow frame takes longer steps, not more: a frame's cloth costs at most this many at any frame time.
const MOST: u32 = 4;
// What a strand keeps of its swing apart from its row's over a `TICK`: below this rings hardly tighten.
const OWN: f64 = 0.09;
// A slower speed is none: a still body's fall into denormal numbers, which the processor takes twice as long over.
const RESTS: f64 = 1e-12;

/// The most bones a cloth swings.
pub const BONES: usize = 128;

impl Cloth {
    /// `bones` swinging under `gravity` (an acceleration in the palette's space), out of `capsules`.
    pub fn new(bones: &[Hung], capsules: Vec<Capsule>, gravity: Vec3, limits: Limits) -> Result<Cloth, Unswung> {
        if bones.len() > BONES {
            return Err(Unswung::Long);
        }
        let mut made: Vec<Bone> = Vec::with_capacity(bones.len());
        for (at, h) in bones.iter().enumerate() {
            if h.after.is_some_and(|a| a >= at) {
                return Err(Unswung::AfterLater { bone: at });
            }
            let mut below = bones.iter().filter(|b| b.after == Some(at));
            let next = below.next().map(|b| b.joint);
            if below.next().is_some() {
                return Err(Unswung::Branch { bone: at });
            }
            if next.is_some() && h.swing.tip.is_some() {
                return Err(Unswung::TipInside { bone: at });
            }
            let tip = next.or(h.swing.tip).filter(|t| norm(sub(*t, h.joint)) > 1e-6).ok_or(Unswung::NoTip { bone: at })?;
            let root = h.after.map_or(at, |a| made[a].root);
            let omega = std::f64::consts::TAU * h.swing.stiff.max(0.0);
            made.push(Bone { slot: h.slot, after: h.after, carries: next.is_some(), root, joint: h.joint, tip, length: norm(sub(tip, h.joint)), omega, damp: h.swing.damp.max(0.0), cone: h.swing.cone.clamp(0.0, std::f64::consts::PI).sin_cos() });
        }
        if let Some(capsule) = capsules.iter().position(|c| made.iter().any(|b| b.slot == c.slot)) {
            return Err(Unswung::OnCloth { capsule });
        }
        if let Some(bone) = made.iter().enumerate().position(|(i, b)| made[..i].iter().any(|a| a.slot == b.slot)) {
            return Err(Unswung::Duplicate { bone });
        }
        let rows = ring::rows(bones);
        let springs = made.iter().map(|b| Spring::over(b.omega, b.damp, TICK)).collect();
        let limits = Limits { gap: limits.gap.min(LONGEST_GAP), ..limits };
        Ok(Cloth { bones: made, capsules, gravity, limits, rows, springs, laid: None })
    }

    /// It with the chains of `roots`, bones hung from none, laid over `legs` each frame.
    pub fn laid_over(mut self, legs: &[Leg], roots: &[usize]) -> Cloth {
        let tips: Vec<Vec3> = self.bones.iter().map(|b| b.tip).collect();
        self.laid = Laid::over(&self.bones, legs, roots, &ring::hoops(&self.rows, &tips, self.gravity));
        self
    }

    /// Whether palette slot `slot` is one of its bones.
    pub fn swings(&self, slot: usize) -> bool {
        self.bones.iter().any(|b| b.slot == slot)
    }

    /// How many bones it swings.
    pub fn bones(&self) -> usize {
        self.bones.len()
    }

    fn slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.bones.iter().map(|b| b.slot).chain(self.capsules.iter().map(|c| c.slot)).chain(self.laid.iter().flat_map(Laid::slots))
    }

    /// The first slot a bone, a capsule or a leg of it reads at or past `len`, the palette's length.
    pub fn past(&self, len: usize) -> Option<usize> {
        self.slots().find(|&s| s >= len)
    }

    /// A state for it at rest, its room made, so advancing and reading it allocate nothing.
    pub fn state(&self) -> State {
        let (n, round) = (self.bones.len(), self.capsules.len());
        let posed = || Posed { joints: Vec::with_capacity(n), aims: Vec::with_capacity(n), pulls: Vec::with_capacity(n), capsules: Vec::with_capacity(round) };
        let room = Room { now: posed(), skins: Vec::with_capacity(n), capsules: Vec::with_capacity(round), springs: Vec::with_capacity(n), shown: Vec::with_capacity(n), laid: self.laid.as_ref().map(Laid::room).unwrap_or_default() };
        State {
            time: None,
            owed: 0.0,
            held: [Vec::with_capacity(n), Vec::with_capacity(n)],
            laid: [false; 2],
            tips: Vec::with_capacity(n),
            speeds: Vec::with_capacity(n),
            shares: Vec::with_capacity(n),
            aims: Vec::with_capacity(n),
            targets: Vec::with_capacity(n),
            turns: Vec::with_capacity(n),
            was: posed(),
            room,
            drapes: true,
        }
    }

    /// Advance this definition's state at `now` seconds. Supply the animated palette or a saved
    /// row per cloth bone in `driven`. Recreate the state whenever the definition changes.
    pub fn advance<T: Slot>(&self, palette: &[T], driven: Option<&[T]>, state: &mut State, now: f64) -> Advanced {
        if !now.is_finite() || state.time.is_some() && (state.was.joints.len() != self.bones.len() || state.was.capsules.len() != self.capsules.len()) {
            return Advanced::Still;
        }
        if self.out_of(palette.len()) || driven.is_some_and(|d| d.len() < self.bones.len()) || state.time.is_some_and(|t| now <= t) {
            return Advanced::Still;
        }
        let mut room = std::mem::take(&mut state.room);
        self.pose(palette, driven, &mut room);
        let elapsed = state.time.map(|t| now - t);
        let mut moved = self.bones.iter().zip(state.was.joints.iter().zip(&room.now.joints)).filter(|(b, _)| b.after.is_none());
        let jumped = moved.any(|(_, (a, b))| norm(sub(*a, *b)) > self.limits.jump);
        let done = match elapsed {
            None => Advanced::New,
            Some(e) if e > self.limits.gap => Advanced::Gap,
            _ if jumped => Advanced::Jump,
            _ => Advanced::Swung,
        };
        match (done, elapsed) {
            (Advanced::Swung, Some(dt)) => {
                self.integrate(state, &mut room, dt);
                self.show(state, &mut room);
            }
            _ => {
                for stood in [&mut state.tips, &mut state.aims, &mut state.targets, &mut room.shown] {
                    stood.clone_from(&room.now.aims);
                }
                for still in [&mut state.speeds, &mut state.shares] {
                    still.clear();
                    still.resize(self.bones.len(), [0.0; 3]);
                }
                state.turns.clear();
                state.turns.resize(self.bones.len(), IDENTITY3);
                state.owed = 0.0;
            }
        }
        let laid = self.laid.as_ref().filter(|_| state.drapes);
        if let Some(laid) = laid {
            laid.lay(&|slot| palette[slot].affine(), &room.now.joints, &mut room.shown, &mut room.laid);
        }
        std::mem::swap(&mut state.was, &mut room.now);
        state.time = Some(now);
        state.held.swap(0, 1);
        state.laid = [laid.is_some(), state.laid[0]];
        state.held[0].clear();
        for (b, tip) in self.bones.iter().zip(&room.shown) {
            let back = room.skins[b.root].inverse().unwrap_or(Affine::IDENTITY);
            state.held[0].push(back.apply(*tip));
        }
        if done != Advanced::Swung {
            let [last, before] = &mut state.held;
            before.clone_from(last);
            state.laid[1] = state.laid[0];
        }
        state.room = room;
        done
    }

    /// Its bones' rows in `palette` into `into`, one a bone in its order, where `into` is given.
    pub fn kept<T: Slot>(&self, palette: &[T], into: Option<&mut [T]>) {
        let Some(into) = into else { return };
        for (row, b) in into.iter_mut().zip(&self.bones) {
            if let Some(&at) = palette.get(b.slot) {
                *row = at;
            }
        }
    }

    /// Its bones in `out`, which a program wrote, turned from where their drivers put them to where `state`'s last frame
    /// swung them, or the frame before it where `earlier`; as they are for a state never advanced.
    pub fn read<T: Slot>(&self, out: &mut [T], state: &State, earlier: bool) {
        let held = &state.held[usize::from(earlier)];
        if self.out_of(out.len()) || held.len() != self.bones.len() {
            return;
        }
        for (k, b) in self.bones.iter().enumerate().rev() {
            let (skin, root) = (out[b.slot].affine(), out[self.bones[b.root].slot].affine());
            let driven = skin.apply(b.joint);
            let joint = b.after.map_or(driven, |a| root.apply(held[a]));
            let (was, now) = (sub(skin.apply(b.tip), driven), sub(root.apply(held[k]), joint));
            let mut turn = to_matrix(between(was, now));
            if state.laid[usize::from(earlier)] {
                let (short, long) = (dot(was, was), dot(now, now));
                stretch(&mut turn, now, scale(was, 1.0 / short - 1.0 / (short * long).sqrt()));
            }
            out[b.slot] = T::of(Affine::about(turn, driven, joint).then_after(&skin));
        }
    }

    fn out_of(&self, len: usize) -> bool {
        self.past(len).is_some()
    }

    fn pose<T: Slot>(&self, palette: &[T], driven: Option<&[T]>, room: &mut Room) {
        let Room { now, skins, .. } = room;
        skins.clear();
        skins.extend(self.bones.iter().enumerate().map(|(k, b)| driven.map_or(palette[b.slot], |d| d[k]).affine()));
        now.joints.clear();
        now.joints.extend(self.bones.iter().zip(&*skins).map(|(b, s)| s.apply(b.joint)));
        now.aims.clear();
        now.aims.extend(self.bones.iter().zip(&*skins).map(|(b, s)| s.apply(b.tip)));
        now.pulls.clear();
        now.pulls.extend(skins.iter().map(|s| sub(self.gravity, mat_vec(&to_matrix(from_matrix(&s.m)), self.gravity))));
        now.capsules.clear();
        now.capsules.extend(self.capsules.iter().map(|c| {
            let s = palette[c.slot].affine();
            (s.apply(c.from), s.apply(c.to), c.radius)
        }));
    }

    fn integrate(&self, state: &mut State, room: &mut Room, dt: f64) {
        let due = state.owed + dt;
        let (ticks, time) = ticks(due);
        let springs = if time > TICK {
            room.springs.clear();
            room.springs.extend(self.bones.iter().map(|b| Spring::over(b.omega, b.damp, time)));
            &room.springs
        } else {
            &self.springs
        };
        let (keep, each) = (OWN.powf(time / TICK), 1.0 / time);
        for tick in 1..=ticks {
            let ends = f64::from(tick) * time - state.owed;
            let (at, middle) = ((ends / dt).clamp(0.0, 1.0), ((ends - 0.5 * time) / dt).clamp(0.0, 1.0));
            room.capsules.clear();
            room.capsules.extend(state.was.capsules.iter().zip(&room.now.capsules).map(|(a, b)| (lerp(a.0, b.0, at), lerp(a.1, b.1, at), b.2)));
            for (k, b) in self.bones.iter().enumerate() {
                let driven = lerp(state.was.joints[k], room.now.joints[k], at);
                let aim = lerp(state.was.aims[k], room.now.aims[k], at);
                let pull = lerp(state.was.pulls[k], room.now.pulls[k], middle);
                let (joint, target) = match b.after {
                    Some(a) => (state.tips[a], add(state.tips[a], mat_vec(&state.turns[a], sub(aim, driven)))),
                    None => (driven, aim),
                };
                let goes = scale(sub(aim, state.aims[k]), each);
                let moves = scale(sub(target, state.targets[k]), each);
                let push = add(pull, scale(sub(goes, moves), 2.0 * b.damp * b.omega));
                let (off, gains) = springs[k].moved(sub(state.tips[k], state.targets[k]), sub(state.speeds[k], moves), push);
                let free = add(target, off);
                let (tip, hangs, way) = self.held(b, joint, target, free, &room.capsules);
                state.speeds[k] = add(add(moves, gains), scale(sub(tip, free), each));
                if dot(state.speeds[k], state.speeds[k]) < RESTS * RESTS {
                    state.speeds[k] = [0.0; 3];
                }
                if b.carries {
                    let turn = turning(hangs, way);
                    state.turns[k] = b.after.map_or(turn, |a| mat_mul(&turn, &state.turns[a]));
                }
                (state.tips[k], state.aims[k], state.targets[k]) = (tip, aim, target);
            }
            self.shared(state, keep, each);
        }
        state.owed = (due - f64::from(ticks) * time).max(0.0);
    }

    fn show(&self, state: &State, room: &mut Room) {
        room.shown.clear();
        for (k, b) in self.bones.iter().enumerate() {
            let (driven, aim) = (room.now.joints[k], room.now.aims[k]);
            let (joint, target) = b.after.map_or((driven, aim), |a| (room.shown[a], add(room.shown[a], mat_vec(&state.turns[a], sub(aim, driven)))));
            let tip = add(state.tips[k], scale(add(state.speeds[k], state.shares[k]), state.owed));
            room.shown.push(self.held(b, joint, target, tip, &room.now.capsules).0);
        }
    }

    fn shared(&self, state: &mut State, keep: f64, each: f64) {
        for row in &self.rows {
            let (mut off, mut speed) = ([0.0; 3], [0.0; 3]);
            for &k in row {
                let k = k as usize;
                off = add(off, sub(state.tips[k], state.aims[k]));
                speed = add(speed, state.speeds[k]);
            }
            let share = (1.0 - keep) / row.len() as f64;
            let (off, speed) = (scale(off, share), scale(speed, share));
            for &k in row {
                let k = k as usize;
                let tip = add(state.aims[k], add(off, scale(sub(state.tips[k], state.aims[k]), keep)));
                state.shares[k] = scale(sub(tip, state.tips[k]), each);
                state.tips[k] = tip;
                state.speeds[k] = add(speed, scale(state.speeds[k], keep));
            }
        }
    }

    fn held(&self, b: &Bone, joint: Vec3, target: Vec3, tip: Vec3, capsules: &[(Vec3, Vec3, f64)]) -> (Vec3, Vec3, Vec3) {
        let aim = unit(sub(target, joint)).unwrap_or([0.0, 0.0, -1.0]);
        let mut tip = tip;
        for &(a, z, radius) in capsules {
            let near = on_segment(a, z, tip);
            let off = sub(tip, near);
            if norm(off) < radius {
                let out = unit(off).or_else(|| unit(cross(sub(z, a), aim))).unwrap_or(aim);
                tip = add(near, scale(out, radius));
            }
        }
        let mut way = unit(sub(tip, joint)).unwrap_or(aim);
        let cos = dot(way, aim);
        let (wide, along) = b.cone;
        if cos < along {
            let side = unit(sub(way, scale(aim, cos))).or_else(|| unit(cross(aim, [1.0, 0.0, 0.0]))).unwrap_or([0.0, 1.0, 0.0]);
            way = add(scale(aim, along), scale(side, wide));
        }
        (add(joint, scale(way, b.length)), aim, way)
    }
}

// A bone laid over a leg is as long as the way between its strand's points there, or the cloth on it folds at its ends.
fn stretch(turn: &mut Mat3, now: Vec3, by: Vec3) {
    for (row, now) in turn.iter_mut().zip(now) {
        *row = add(*row, scale(by, now));
    }
}

fn ticks(due: f64) -> (u32, f64) {
    let whole = (due / TICK + 1e-6).floor() as u32;
    if whole > MOST {
        (MOST, due / f64::from(MOST))
    } else {
        (whole, TICK)
    }
}

#[cfg(test)]
#[path = "cloth_tests.rs"]
mod tests;

#[cfg(test)]
mod rate_tests;
