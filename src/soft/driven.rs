// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Opt-in pose corrections and motion gates. See the [guide](https://github.com/tonewright/legato/blob/main/docs/DRIVEN.md).
use super::{Bone, Frame, FrameError, Limits, Mat3, Moved, Pose, Slot, Soft, Step, Timestamp, Vec3, Workspace};
use sample::{Layout, Sample};

mod correction;
mod definition;
mod sample;
mod signal;
mod table;

pub(crate) use definition::orthogonal;

/// Inputs borrowed only while building a driven definition.
#[derive(Clone, Copy, Debug)]
pub struct Config<'a> {
    /// Bones in parent-first order. A spring is optional on each.
    pub bones: &'a [Bone],
    /// Time and distance thresholds for resetting history.
    pub limits: Limits,
    /// Drivers that measure relative directions.
    pub directions: &'a [Direction],
    /// Drivers that measure a three-point bend.
    pub bends: &'a [Bend],
    /// At most one target per bone. Every driver needs a target.
    pub targets: &'a [Target<'a>],
}

/// An animated direction in bind coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Axis {
    /// Animated palette slot.
    pub slot: usize,
    /// Nonzero direction, normalized during construction.
    pub bind: Vec3,
}

/// A bind-space point carried by one animated palette row.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Point {
    /// Animated palette slot.
    pub slot: usize,
    /// Position in bind-space scene units.
    pub bind: Vec3,
}

/// Instantaneous unsigned bend along three ordered points, straight at zero.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bend {
    /// Start, joint and end, in chain order.
    pub points: [Point; 3],
    /// Start responding above this angle in radians, in [0, pi).
    pub onset_radians: f64,
}
impl Bend {
    /// Pose matrix for a gain per unit of excess cosine. Use one matrix and no lag.
    pub fn coefficients(gain: Vec3) -> Mat3 {
        gain.map(|v| [v, 0., 0.])
    }
}

#[derive(Clone, Debug)]
struct BendSource {
    points: [Point; 3],
    cutoff: f64,
}

/// Smoothly open a local display gate as relative direction speed increases.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Activation {
    /// Closed at or below this nonnegative chord speed per second.
    pub low: f64,
    /// Open at or above this speed, strictly greater than low.
    pub high: f64,
    /// Positive exponential smoothing time constant in seconds.
    pub seconds: f64,
}

/// One or two directions measured against the same animated reference.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Direction {
    /// Palette slot whose linear transform cancels common motion.
    pub reference: usize,
    /// First source.
    pub first: Axis,
    /// Additional source, in coefficient order.
    pub second: Option<Axis>,
    /// Positive smoothing time constant for transient displacement.
    pub lag_seconds: Option<f64>,
    /// Optional gate for the entire local response of every target.
    pub activation: Option<Activation>,
}
impl Direction {
    fn axes(&self) -> impl Iterator<Item = Axis> {
        std::iter::once(self.first).chain(self.second)
    }
    fn slots(&self) -> impl Iterator<Item = usize> {
        std::iter::once(self.reference).chain(self.axes().map(|a| a.slot))
    }
    fn valid(&self) -> bool {
        self.lag_seconds.is_none_or(|t| t.is_finite() && t > 0.)
            && self.activation.is_none_or(|a| {
                a.low >= 0. && a.high.is_finite() && a.high > a.low && a.seconds.is_finite() && a.seconds > 0.
            })
    }
}

/// The driver of a target, by its index in the matching slice of [`Config`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Driver {
    /// An entry of [`Config::directions`].
    Direction(usize),
    /// An entry of [`Config::bends`].
    Bend(usize),
}

/// Map direction changes or a bend signal to translation or fractional scale. Each nonempty slice
/// contains one matrix per driver axis. Rows correspond to the output components.
#[derive(Clone, Copy, Debug)]
pub struct Map<'a> {
    /// Change from bind, or one [Bend::coefficients] matrix.
    pub pose: &'a [Mat3],
    /// Difference from the running mean.
    pub lag: &'a [Mat3],
    /// Symmetric limits after summation, before influence and activation.
    pub limit: Vec3,
}

/// Independent fractional scale about the target joint.
#[derive(Clone, Copy, Debug)]
pub struct Scale<'a> {
    /// Orthonormal bind axes as columns.
    pub basis: Mat3,
    /// Each limit must be less than one.
    pub map: Map<'a>,
}

/// An optional correction and gate on one bone.
#[derive(Clone, Copy, Debug)]
pub struct Target<'a> {
    /// Index in the bone slice.
    pub bone: usize,
    /// The signal behind both maps and the gate.
    pub driver: Driver,
    /// Bind-space offset in scene units.
    pub translation: Option<Map<'a>>,
    /// Independent local scale.
    pub scale: Option<Scale<'a>>,
}

/// Errors returned by [`Driven::new`]. Each index refers to the matching slice of [`Config`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ConfigError {
    /// Invalid bones or limits.
    Spring(super::ConfigError),
    /// No drivers or no targets.
    Empty,
    /// Invalid settings, a source that is also an additive output, or no target.
    Direction(usize),
    /// Invalid settings, a source that is also an additive output, or no target.
    Bend(usize),
    /// Invalid map, unknown bone or driver, a second target on one bone, or nothing to apply.
    Target(usize),
}

// Allow f32 roundoff in unit-length and orthogonality checks.
pub(crate) const BASIS_TOLERANCE: f64 = 1e-6;
// Up to 12 products per component, each input bounded by two. Leave rounding headroom.
pub(crate) const MAP_HEADROOM: f64 = 32.;

#[derive(Clone, Debug, PartialEq)]
struct Channel {
    // Pose then lag, in GPU table order. Keep both terms in one allocation.
    terms: std::sync::Arc<[Mat3]>,
    pose_len: usize,
    limit: Vec3,
}
#[derive(Clone, Debug, PartialEq)]
struct Binding {
    driver: usize,
    mapping: usize,
    gated: bool,
}
#[derive(Clone, Debug, PartialEq)]
struct Mapping {
    translation: Option<Channel>,
    scale: Option<(Mat3, Channel)>,
    same_map: bool,
    aligned: bool,
}

/// Immutable definition. Drivers share history across targets of one instance.
#[derive(Clone, Debug)]
pub struct Driven {
    soft: Soft,
    layout: Layout,
    directions: Vec<Direction>,
    bends: Vec<BendSource>,
    batches: Vec<signal::Batch>,
    // Sampling needs driver slots even with compact bone rows.
    last_source: usize,
    plan: definition::Plan,
}
/// Per-instance history of springs and sampled signals.
#[derive(Clone, Debug)]
pub struct State {
    soft: super::State,
    signals: Box<[signal::History]>,
    rates: Box<[signal::Rates]>,
    current: Sample,
    previous: Sample,
}

fn source_slots<'a>(directions: &'a [Direction], bends: &'a [BendSource]) -> impl Iterator<Item = usize> + 'a {
    directions.iter().flat_map(Direction::slots).chain(bends.iter().flat_map(|b| b.points.map(|p| p.slot)))
}

impl Driven {
    /// Set display weights in bone order. Recreate state after changing the definition.
    pub fn with_influence(mut self, weights: &[f32]) -> Option<Self> {
        let targets = &self.plan.indices;
        self.soft.set_weights(weights, |bone| targets[bone].is_none())?;
        Some(self)
    }
    /// Number of compact animation rows.
    pub fn bone_count(&self) -> usize {
        self.soft.bone_count()
    }
    /// Bone rows, then direction references and axes, then bend points.
    pub fn input_slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.soft.input_slots().chain(source_slots(&self.directions, &self.bends))
    }
    /// Destinations in bone order.
    pub fn output_slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.soft.output_slots()
    }
    /// Destinations receiving deltas.
    pub fn additive_slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.soft.additive_slots()
    }
    /// Required palette length, or None on overflow.
    pub fn required_slots(&self) -> Option<usize> {
        crate::palette_size(self.input_slots().chain(self.additive_slots()))
    }
    /// Create independent instance history.
    pub fn create_state(&self) -> State {
        State {
            soft: self.soft.create_state(),
            rates: vec![signal::Rates::default(); self.batches.len()].into_boxed_slice(),
            signals: vec![signal::History::default(); self.directions.len() + self.bends.len()].into_boxed_slice(),
            current: Sample::new(self),
            previous: Sample::new(self),
        }
    }
    /// Allocate once per evaluation worker.
    pub fn create_workspace(&self) -> Workspace {
        Workspace::new(self.workspace_len())
    }

    fn workspace_len(&self) -> usize {
        self.layout.workspace_len(self.bone_count())
    }

    /// Sample the original palette. Compact rows replace bone inputs only.
    /// Prepares targeted spring motion for both evaluation passes.
    pub fn step<T: Slot>(&self, state: &mut State, pose: Pose<'_, T>, now: Timestamp) -> Result<Step, FrameError> {
        self.soft.check_state(&state.soft)?;
        if self.last_source >= pose.palette.len() {
            let slot = source_slots(&self.directions, &self.bends)
                .find(|&s| s >= pose.palette.len())
                .unwrap_or(self.last_source);
            return Err(FrameError::MissingSlot(slot));
        }
        let Some(mut frame) = self.soft.step_checked(&mut state.soft, pose, now, self.layout.integration())? else {
            return Ok(Step::Unchanged);
        };
        for (batch, rates) in self.batches.iter().zip(&mut state.rates) {
            let updated = batch.sample(&self.directions, &mut state.signals, &pose, rates, frame);
            frame.fill(updated);
        }
        for (bend, history) in self.bends.iter().zip(&mut state.signals[self.directions.len()..]) {
            frame.fill(bend.sample(history, &pose, frame.same()));
        }
        let step = frame.step;
        if step == Step::Advanced {
            std::mem::swap(&mut state.current, &mut state.previous);
        } else if !frame.same() {
            state.previous.clear();
        }
        if step != Step::Unchanged {
            state.current.prepare(self, &state.soft, &state.signals, &pose);
        }
        Ok(step)
    }

    /// Apply saved motion to the requested animated frame. Uses inline storage through 32 bones.
    /// Changed poses recompute motion without modifying history.
    pub fn evaluate<T: Slot>(&self, state: &State, palette: &mut [T], frame: Frame) -> Result<(), FrameError> {
        Workspace::temporary(self.workspace_len(), |moved| self.write(state, palette, frame, moved))
    }
    /// Apply saved motion using reusable storage.
    pub fn evaluate_with_workspace<T: Slot>(
        &self,
        state: &State,
        palette: &mut [T],
        frame: Frame,
        workspace: &mut Workspace,
    ) -> Result<(), FrameError> {
        self.write(state, palette, frame, workspace.prepare(self.workspace_len()))
    }
    fn write<T: Slot>(
        &self,
        state: &State,
        palette: &mut [T],
        frame: Frame,
        moved: &mut [Moved],
    ) -> Result<(), FrameError> {
        let sample = if frame == Frame::Previous { &state.previous } else { &state.current };
        sample.write(self, &state.soft, palette, frame, moved)
    }
}
