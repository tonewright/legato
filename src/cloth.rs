// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Secondary motion for bone chains with cone limits, capsule collisions and optional ring coupling.
//! Advance once per frame and read the resulting pose as often as needed. The solver targets 120 Hz
//! and takes at most four steps per update.

use crate::collision::{Capsule, Collider, DrapeError};
use crate::{Frame, FrameError, Identity, Limits, Pose, Slot, Step, Timestamp};
use legato_math::{
    Affine, IDENTITY3, Mat3, Vec3, add, between, cross, dot, from_matrix, lerp, mat_mul, mat_vec, norm, on_segment,
    scale, sub, to_matrix, turning, unit,
};

mod laid;
mod ring;
mod spring;
mod table;

use laid::Laid;
use spring::Spring;

/// Motion settings for a single chain segment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Swing {
    /// Nonnegative natural frequency in hertz.
    pub stiff: f64,
    /// Damping ratio. Zero is undamped and one is critical.
    pub damp: f64,
    /// Maximum deflection from the driven direction in radians, from zero through pi.
    pub cone: f64,
    /// Rest endpoint in scene units. Required only for the last bone in the chain.
    pub tip: Option<Vec3>,
    /// Optional coupling group for the first bone of a chain.
    pub ring: Option<Ring>,
}

/// Couples strands with the same ring ID so they share motion.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ring {
    /// Group identifier scoped to this cloth definition.
    pub id: u32,
}

/// Upper bound in seconds for the configured reset gap on CPU and GPU.
pub const LONGEST_GAP: f64 = 0.25;

/// Acceleration and a unit direction for geometry without a usable axis.
/// A plain acceleration vector uses its direction, or negative Z at zero gravity.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gravity {
    pub(crate) acceleration: Vec3,
    pub(crate) down: Vec3,
}

impl Gravity {
    /// Earth gravity in scene units. Supply the positive length in metres of one scene unit.
    pub fn earth(up: Vec3, metres_per_unit: f64) -> Option<Self> {
        if !metres_per_unit.is_finite() || metres_per_unit <= 0.0 {
            return None;
        }
        let down = scale(unit(up)?, -1.0);
        Self::with_down(scale(down, 9.80665 / metres_per_unit), down)
    }

    /// Choose the fallback independently of acceleration, including in zero gravity.
    pub fn with_down(acceleration: Vec3, down: Vec3) -> Option<Self> {
        if !norm(acceleration).is_finite() {
            return None;
        }
        Some(Self { acceleration, down: unit(down)? })
    }
}

impl From<Vec3> for Gravity {
    fn from(acceleration: Vec3) -> Self {
        Self { acceleration, down: unit(acceleration).unwrap_or([0.0, 0.0, -1.0]) }
    }
}

/// A chain segment with a bind-space pivot and an optional parent.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hung {
    /// Unique animated palette index to read and update.
    pub slot: usize,
    /// Parent bone index in definition order, or None for a root.
    pub after: Option<usize>,
    /// Rest pivot in the common bind space.
    pub joint: Vec3,
    /// Dynamics and endpoint for this segment.
    pub swing: Swing,
}

/// Errors returned by [`Cloth::new`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConfigError {
    /// The parent must precede its child.
    AfterLater {
        /// Zero-based index in the bone slice.
        bone: usize,
    },
    /// Missing endpoint, nonfinite length or length at most 1e-6 scene units.
    NoTip {
        /// Zero-based index in the bone slice.
        bone: usize,
    },
    /// Only a terminal bone may specify an explicit endpoint.
    TipInside {
        /// Zero-based index in the bone slice.
        bone: usize,
    },
    /// A segment has multiple children. Each chain must be linear.
    Branch {
        /// Zero-based index in the bone slice.
        bone: usize,
    },
    /// A capsule reads a palette slot written by this cloth.
    OnCloth {
        /// Zero-based index in the capsule list.
        capsule: usize,
    },
    /// A cloth bone shares an output slot with a preceding bone.
    Duplicate {
        /// Zero-based index in the bone slice.
        bone: usize,
    },
    /// The gap or jump threshold is outside the supported range.
    InvalidLimits,
    /// Gravity or its fallback direction is invalid.
    InvalidGravity,
    /// Capsule geometry is invalid. Check endpoints and radius.
    InvalidCapsule {
        /// Zero-based index in the capsule list.
        capsule: usize,
    },
    /// Frequency, damping or cone angle is outside the supported range.
    InvalidSwing {
        /// Zero-based index in the bone slice.
        bone: usize,
    },
}

impl ConfigError {
    /// Index of the invalid bone, or `None` for errors unrelated to a specific bone.
    pub fn bone(&self) -> Option<usize> {
        match *self {
            ConfigError::AfterLater { bone }
            | ConfigError::NoTip { bone }
            | ConfigError::TipInside { bone }
            | ConfigError::Branch { bone }
            | ConfigError::Duplicate { bone }
            | ConfigError::InvalidSwing { bone } => Some(bone),
            _ => None,
        }
    }
}

/// Rest geometry and settings for one cloth definition.
#[derive(Clone, Debug)]
pub struct Config<'a> {
    /// Unbranched chains in parent-first order.
    pub bones: &'a [Hung],
    /// Animated contacts in the same bind space as the chains.
    pub capsules: Vec<Capsule>,
    /// Acceleration in scene units per second squared and a fallback direction.
    pub gravity: Gravity,
    /// History reset thresholds. The gap is capped at 0.25 seconds.
    pub limits: Limits,
}

/// An immutable set of chains and their collision settings.
#[derive(Clone, Debug)]
pub struct Cloth {
    id: Identity,
    bones: Vec<Bone>,
    capsules: Vec<Capsule>,
    gravity: Vec3,
    down: Vec3,
    gap_us: u32,
    jump: f64,
    rows: Vec<Vec<usize>>,
    springs: Vec<Spring>,
    laid: Option<Laid>,
}

#[derive(Clone, Copy, Debug)]
struct Bone {
    influence: f32,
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

/// Simulation history and scratch storage for one instance of a cloth definition.
#[derive(Clone, Debug)]
pub struct State {
    id: Identity,
    time: Option<Timestamp>,
    // Signed remainder in thirds of a microsecond, shared with the compute clock.
    owed: i32,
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
    /// Enable or disable the final drape pass over the configured colliders for this instance.
    pub fn set_drapes(&mut self, enabled: bool) {
        self.drapes = enabled;
    }
}

#[derive(Clone, Copy, Debug)]
struct Contact {
    from: Vec3,
    to: Vec3,
    radius: f64,
    low: Vec3,
    high: Vec3,
}

impl Contact {
    fn new(from: Vec3, to: Vec3, radius: f64) -> Self {
        let low = std::array::from_fn(|i| from[i].min(to[i]) - radius);
        let high = std::array::from_fn(|i| from[i].max(to[i]) + radius);
        Self { from, to, radius, low, high }
    }

    fn outside(&self, point: Vec3) -> bool {
        (0..3).any(|i| point[i] < self.low[i] || point[i] > self.high[i])
    }
}

#[derive(Clone, Debug, Default)]
struct Posed {
    lengths: Vec<f64>,
    joints: Vec<Vec3>,
    aims: Vec<Vec3>,
    pulls: Vec<Vec3>,
    capsules: Vec<Contact>,
}

#[derive(Clone, Debug, Default)]
struct Room {
    now: Posed,
    skins: Vec<Affine>,
    capsules: Vec<Contact>,
    springs: Vec<Spring>,
    shown: Vec<Vec3>,
    laid: laid::Room,
}

// A step's length is part of how a ring swings: a share moves its tips off their bones' length, and the next step puts
// them back as a spring whose stiffness goes by the step squared. So it is a time's, never a share of
// a frame's.
const UNITS: i32 = crate::gpu::cloth::CLOTH_UNITS as i32;
const SECONDS_PER_UNIT: f64 = 1e-6 / UNITS as f64;
pub(crate) const TICK_UNITS: u32 = 1_000_000 * UNITS as u32 / 120;
const TICK: f64 = 1.0 / 120.0;
// A slow frame takes longer steps, not more: a frame's cloth costs at most this many at any frame time.
pub(crate) const MOST: u32 = 4;
// What a strand keeps of its swing apart from its row's over a `TICK`: below this rings hardly tighten.
pub(crate) const OWN: f64 = 0.09;
// A slower speed is none: a still body's fall into denormal numbers, which the processor takes twice as long over.
const RESTS: f64 = 1e-12;

impl Cloth {
    /// Validate and own a set of chains. GPU workgroup limits apply only at preparation time.
    pub fn new(config: Config<'_>) -> Result<Self, ConfigError> {
        let Config { bones, capsules, gravity, limits } = config;
        let Gravity { acceleration: gravity, down } = gravity;
        if !limits.valid() {
            return Err(ConfigError::InvalidLimits);
        }
        if !norm(gravity).is_finite() {
            return Err(ConfigError::InvalidGravity);
        }
        for (capsule, c) in capsules.iter().enumerate() {
            if !norm(c.from).is_finite() || !norm(c.to).is_finite() || !c.radius.is_finite() || c.radius <= 0.0 {
                return Err(ConfigError::InvalidCapsule { capsule });
            }
        }
        let mut children = vec![None; bones.len()];
        for (at, h) in bones.iter().enumerate() {
            if let Some(parent) = h.after {
                if parent >= at {
                    return Err(ConfigError::AfterLater { bone: at });
                }
                if children[parent].replace(h.joint).is_some() {
                    return Err(ConfigError::Branch { bone: parent });
                }
            }
        }
        let mut made: Vec<Bone> = Vec::with_capacity(bones.len());
        let mut slots = std::collections::BTreeSet::new();
        for (at, h) in bones.iter().enumerate() {
            let next = children[at];
            if !slots.insert(h.slot) {
                return Err(ConfigError::Duplicate { bone: at });
            }
            if next.is_some() && h.swing.tip.is_some() {
                return Err(ConfigError::TipInside { bone: at });
            }
            let tip = next.or(h.swing.tip).ok_or(ConfigError::NoTip { bone: at })?;
            let length = norm(sub(tip, h.joint));
            if !length.is_finite() || length <= 1e-6 {
                return Err(ConfigError::NoTip { bone: at });
            }
            let root = h.after.map_or(at, |a| made[a].root);
            let omega = std::f64::consts::TAU * h.swing.stiff;
            if !(omega * omega).is_finite()
                || omega < 0.0
                || !(omega * h.swing.damp).powi(2).is_finite()
                || h.swing.damp < 0.0
                || !(0.0..=std::f64::consts::PI).contains(&h.swing.cone)
            {
                return Err(ConfigError::InvalidSwing { bone: at });
            }
            made.push(Bone {
                influence: 1.0,
                slot: h.slot,
                after: h.after,
                carries: next.is_some(),
                root,
                joint: h.joint,
                tip,
                length,
                omega,
                damp: h.swing.damp,
                cone: h.swing.cone.sin_cos(),
            });
        }
        if let Some(capsule) = capsules.iter().position(|c| slots.contains(&c.slot)) {
            return Err(ConfigError::OnCloth { capsule });
        }
        let rows = ring::rows(bones);
        let springs = made.iter().map(|b| Spring::over(b.omega, b.damp, TICK)).collect();
        let gap_us =
            Timestamp::from_seconds(limits.gap.min(LONGEST_GAP)).ok_or(ConfigError::InvalidLimits)?.as_micros() as u32;
        Ok(Cloth {
            id: Identity::default(),
            bones: made,
            capsules,
            gravity,
            down,
            gap_us,
            jump: limits.jump,
            rows,
            springs,
            laid: None,
        })
    }

    /// Set display influence in definition order. Each weight must be finite and in [0, 1].
    /// Returns a new definition requiring fresh state, or None for invalid input.
    /// Articulated draping requires full influence.
    pub fn with_influence(mut self, weights: &[f32]) -> Option<Self> {
        if weights.len() != self.bones.len() || !weights.iter().all(|w| (0.0..=1.0).contains(w)) {
            return None;
        }
        if self.laid.is_some() && weights.iter().any(|&w| w != 1.0) {
            return None;
        }
        for (i, &weight) in weights.iter().enumerate() {
            let carried = self.bones[i].after.is_some_and(|p| self.bones[p].influence >= 0.0);
            // Negative one preserves an entirely passive prefix byte for byte, even far from the origin.
            self.bones[i].influence = if weight == 0.0 && !carried { -1.0 } else { weight };
        }
        self.id = Identity::default();
        Some(self)
    }

    /// Build a definition with an articulated contact field. Root indices refer to the bone list.
    pub fn with_drape(mut self, colliders: &[Collider], roots: &[usize]) -> Result<Self, DrapeError> {
        if self.bones.iter().any(|b| b.influence != 1.0) {
            return Err(DrapeError::Influence);
        }
        if roots.is_empty() || colliders.is_empty() {
            return Err(DrapeError::Empty);
        }
        for &root in roots {
            if self.bones.get(root).is_none_or(|bone| bone.after.is_some()) {
                return Err(DrapeError::InvalidRoot(root));
            }
        }
        let tips: Vec<Vec3> = self.bones.iter().map(|b| b.tip).collect();
        let hoops = ring::hoops(&self.rows, &tips, unit(self.gravity).unwrap_or(self.down));
        self.laid = Some(Laid::over(&self.bones, colliders, roots, &hoops)?);
        self.id = Identity::default();
        Ok(self)
    }

    /// Whether this definition has a prepared contact field.
    pub fn has_drape(&self) -> bool {
        self.laid.is_some()
    }

    /// Number of compact input rows.
    pub fn bone_count(&self) -> usize {
        self.bones.len()
    }

    /// Bone slots, then capsule slots, then every articulated segment slot in definition order.
    pub fn input_slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.base_slots().chain(self.laid.iter().flat_map(|field| field.slots(None)))
    }

    /// Written bone slots in definition order.
    pub fn output_slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.bones.iter().map(|b| b.slot)
    }

    /// Full palette length including all colliders. None on index overflow.
    pub fn required_slots(&self) -> Option<usize> {
        crate::palette_size(self.input_slots())
    }

    fn base_slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.output_slots().chain(self.capsules.iter().map(|c| c.slot))
    }

    /// Allocate history and scratch space for one instance at rest.
    pub fn create_state(&self) -> State {
        let (n, round) = (self.bones.len(), self.capsules.len());
        let posed = || Posed {
            lengths: Vec::with_capacity(n),
            joints: Vec::with_capacity(n),
            aims: Vec::with_capacity(n),
            pulls: Vec::with_capacity(n),
            capsules: Vec::with_capacity(round),
        };
        let room = Room {
            now: posed(),
            skins: Vec::with_capacity(n),
            capsules: Vec::with_capacity(round),
            springs: Vec::with_capacity(n),
            shown: Vec::with_capacity(n),
            laid: self.laid.as_ref().map(Laid::room).unwrap_or_default(),
        };
        State {
            id: self.id.clone(),
            time: None,
            owed: 0,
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

    /// Advance once. The palette provides capsule and collider transforms even with compact bone rows.
    pub fn step<T: Slot>(&self, state: &mut State, pose: Pose<'_, T>, now: Timestamp) -> Result<Step, FrameError> {
        self.id.check(&state.id)?;
        if pose.mask.is_some() || pose.travel != [0.0; 3] {
            return Err(FrameError::UnsupportedPose);
        }
        let (palette, driven) = (pose.palette, pose.rows);
        if driven.is_some_and(|rows| rows.len() < self.bones.len()) {
            return Err(FrameError::MissingRows);
        }
        let skip = if driven.is_some() { self.bones.len() } else { 0 };
        let laid = self.laid.as_ref().filter(|field| state.drapes && field.slots(pose.colliders).next().is_some());
        let contacts = laid.into_iter().flat_map(|field| field.slots(pose.colliders));
        if let Some(slot) = self.base_slots().skip(skip).chain(contacts).find(|&slot| slot >= palette.len()) {
            return Err(FrameError::MissingSlot(slot));
        }
        let elapsed = match state.time {
            None => None,
            Some(old) => match now.since(old) {
                None => return Ok(Step::Unchanged),
                Some(us) => Some(us),
            },
        };
        let mut room = std::mem::take(&mut state.room);
        self.pose(palette, driven, &mut room);
        let mut moved =
            self.bones.iter().zip(state.was.joints.iter().zip(&room.now.joints)).filter(|(b, _)| b.after.is_none());
        let jumped = moved.any(|(_, (a, b))| norm(sub(*a, *b)) > self.jump);
        let done = match elapsed {
            None => Step::New,
            Some(e) if e > u64::from(self.gap_us) => Step::Gap,
            _ if jumped => Step::Jump,
            _ => Step::Advanced,
        };
        match (done, elapsed) {
            (Step::Advanced, Some(dt)) => {
                self.integrate(state, &mut room, dt as i32);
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
                state.owed = 0;
            }
        }
        if let Some(laid) = laid {
            laid.lay(pose.colliders, &|slot| palette[slot].affine(), &room.now.joints, &mut room.shown, &mut room.laid);
        }
        std::mem::swap(&mut state.was, &mut room.now);
        state.time = Some(now);
        state.held.swap(0, 1);
        state.laid = [laid.is_some(), state.laid[0]];
        state.held[0].clear();
        for (b, tip) in self.bones.iter().zip(&room.shown) {
            // Roots precede their descendants. Reuse each root's scratch slot for its inverse.
            let root = &mut room.skins[b.root];
            if b.after.is_none() {
                *root = root.inverse().unwrap_or(Affine::IDENTITY);
            }
            state.held[0].push(root.apply(*tip));
        }
        if done != Step::Advanced {
            let [last, before] = &mut state.held;
            before.clone_from(last);
            state.laid[1] = state.laid[0];
        }
        state.room = room;
        Ok(done)
    }

    /// Apply the requested history to the matching animated pose.
    pub fn evaluate<T: Slot>(&self, state: &State, out: &mut [T], frame: Frame) -> Result<(), FrameError> {
        self.id.check(&state.id)?;
        if let Some(slot) = self.bones.iter().map(|b| b.slot).find(|&slot| slot >= out.len()) {
            return Err(FrameError::MissingSlot(slot));
        }
        let earlier = frame == Frame::Previous;
        let held = &state.held[usize::from(earlier)];
        if state.time.is_none() {
            return Ok(());
        }
        for (k, b) in self.bones.iter().enumerate().rev() {
            if b.influence < 0.0 {
                continue;
            }
            let (skin, root) = (out[b.slot].affine(), out[self.bones[b.root].slot].affine());
            let driven = skin.apply(b.joint);
            let joint = b.after.map_or(driven, |a| root.apply(held[a]));
            let (was, now) = (sub(skin.apply(b.tip), driven), sub(root.apply(held[k]), joint));
            let mut turn = to_matrix(between(was, now));
            if state.laid[usize::from(earlier)] {
                let (short, long) = (dot(was, was), dot(now, now));
                if short > 0.0 && long > 0.0 {
                    stretch(&mut turn, now, scale(was, 1.0 / short - 1.0 / (short * long).sqrt()));
                }
            }
            out[b.slot] = T::of(Affine::about(turn, driven, joint).then_after(&skin));
        }
        Ok(())
    }

    fn pose<T: Slot>(&self, palette: &[T], driven: Option<&[T]>, room: &mut Room) {
        let Room { now, skins, .. } = room;
        skins.clear();
        skins.extend(
            self.bones.iter().enumerate().map(|(k, b)| driven.map_or_else(|| palette[b.slot], |d| d[k]).affine()),
        );
        now.joints.clear();
        now.joints.extend(self.bones.iter().zip(&*skins).map(|(b, s)| s.apply(b.joint)));
        now.aims.clear();
        now.aims.extend(self.bones.iter().zip(&*skins).map(|(b, s)| s.apply(b.tip)));
        now.lengths.clear();
        now.lengths.extend(now.aims.iter().zip(&now.joints).map(|(&a, &j)| norm(sub(a, j))));
        now.pulls.clear();
        now.pulls.extend(skins.iter().map(|s| sub(self.gravity, mat_vec(&to_matrix(from_matrix(&s.m)), self.gravity))));
        now.capsules.clear();
        now.capsules.extend(self.capsules.iter().map(|c| {
            let s = palette[c.slot].affine();
            // A sphere stays spherical under uniform scale. Use the largest transformed
            // basis length as its circular radius under axis-dependent scale.
            let size = (0..3).map(|i| norm(legato_math::column(&s.m, i))).fold(0.0, f64::max);
            Contact::new(s.apply(c.from), s.apply(c.to), c.radius * size)
        }));
    }

    fn integrate(&self, state: &mut State, room: &mut Room, micros: i32) {
        // The configured reset gap bounds an integrated frame to 250,000 microseconds.
        let dt = f64::from(micros) * 1e-6;
        let (ticks, time, left) = ticks(micros * UNITS + state.owed);
        let springs = if time > TICK {
            room.springs.clear();
            room.springs.extend(self.bones.iter().map(|b| Spring::over(b.omega, b.damp, time)));
            &room.springs
        } else {
            &self.springs
        };
        let (keep, each) = (OWN.powf(time / TICK), 1.0 / time);
        for tick in 1..=ticks {
            let ends = f64::from(tick) * time - f64::from(state.owed) * SECONDS_PER_UNIT;
            let (at, middle) = ((ends / dt).clamp(0.0, 1.0), ((ends - 0.5 * time) / dt).clamp(0.0, 1.0));
            room.capsules.clear();
            room.capsules.extend(
                state
                    .was
                    .capsules
                    .iter()
                    .zip(&room.now.capsules)
                    .map(|(a, b)| Contact::new(lerp(a.from, b.from, at), lerp(a.to, b.to, at), b.radius)),
            );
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
                let (off, gains) =
                    springs[k].moved(sub(state.tips[k], state.targets[k]), sub(state.speeds[k], moves), push);
                let free = add(target, off);
                // Interpolate lengths separately so turning a rigid segment cannot shorten it.
                let old_length = state.was.lengths[k];
                let new_length = room.now.lengths[k];
                let length = old_length + (new_length - old_length) * at;
                let (tip, hangs, way) = self.held(b, joint, target, free, length, &room.capsules);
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
        state.owed = left;
    }

    fn show(&self, state: &State, room: &mut Room) {
        room.shown.clear();
        for (k, b) in self.bones.iter().enumerate() {
            let (driven, aim) = (room.now.joints[k], room.now.aims[k]);
            let (joint, target) = b.after.map_or((driven, aim), |a| {
                (room.shown[a], add(room.shown[a], mat_vec(&state.turns[a], sub(aim, driven))))
            });
            let tip = add(
                state.tips[k],
                scale(add(state.speeds[k], state.shares[k]), f64::from(state.owed.max(0)) * SECONDS_PER_UNIT),
            );
            if b.influence <= 0.0 {
                room.shown.push(if b.influence < 0.0 { aim } else { add(joint, sub(aim, driven)) });
                continue;
            }
            let (target, tip) = if b.influence == 1.0 {
                (target, tip)
            } else {
                let base = add(joint, sub(aim, driven));
                let w = f64::from(b.influence);
                (lerp(base, target, w), lerp(base, tip, w))
            };
            room.shown.push(self.held(b, joint, target, tip, room.now.lengths[k], &room.now.capsules).0);
        }
    }

    fn shared(&self, state: &mut State, keep: f64, each: f64) {
        for row in &self.rows {
            let (mut off, mut speed) = ([0.0; 3], [0.0; 3]);
            for &k in row {
                off = add(off, sub(state.tips[k], state.aims[k]));
                speed = add(speed, state.speeds[k]);
            }
            let share = (1.0 - keep) / row.len() as f64;
            let (off, speed) = (scale(off, share), scale(speed, share));
            for &k in row {
                let tip = add(state.aims[k], add(off, scale(sub(state.tips[k], state.aims[k]), keep)));
                state.shares[k] = scale(sub(tip, state.tips[k]), each);
                state.tips[k] = tip;
                state.speeds[k] = add(speed, scale(state.speeds[k], keep));
            }
        }
    }

    fn held(
        &self,
        b: &Bone,
        joint: Vec3,
        target: Vec3,
        tip: Vec3,
        length: f64,
        capsules: &[Contact],
    ) -> (Vec3, Vec3, Vec3) {
        let aim = unit(sub(target, joint)).unwrap_or(self.down);
        let length = if length > 1e-12 && length.is_finite() { length } else { b.length };
        let mut tip = tip;
        for c in capsules {
            if c.outside(tip) {
                continue;
            }
            let (a, z, radius) = (c.from, c.to, c.radius);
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
            let side = unit(sub(way, scale(aim, cos)))
                .or_else(|| unit(cross(aim, [1.0, 0.0, 0.0])))
                .unwrap_or([0.0, 1.0, 0.0]);
            way = add(scale(aim, along), scale(side, wide));
        }
        (add(joint, scale(way, length)), aim, way)
    }
}

// Drape corrections can change the distance between adjacent chain points.
fn stretch(turn: &mut Mat3, now: Vec3, by: Vec3) {
    for (row, now) in turn.iter_mut().zip(now) {
        *row = add(*row, scale(by, now));
    }
}

// A tick boundary can round down by one third of a microsecond on our input clock.
// Take that tick now and carry the deficit. Dropping it would introduce clock drift.
fn ticks(due: i32) -> (u32, f64, i32) {
    let whole = (due + UNITS / 2) as u32 / TICK_UNITS;
    if whole > MOST {
        (MOST, f64::from(due) * SECONDS_PER_UNIT / f64::from(MOST), 0)
    } else {
        (whole, TICK, due - (whole * TICK_UNITS) as i32)
    }
}

#[cfg(test)]
#[path = "cloth_tests.rs"]
mod tests;

#[cfg(test)]
mod rate_tests;
