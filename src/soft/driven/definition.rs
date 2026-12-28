// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Validate in caller order, then compile shared mappings and driver bindings.
use super::{
    BASIS_TOLERANCE, BendSource, Binding, Channel, Config, ConfigError, Direction, Driven, Driver, MAP_HEADROOM, Map,
    Mapping, Mat3, Soft, Vec3, signal, source_slots,
};
use legato_math::{dot, unit};
use std::sync::Arc;

pub(crate) fn orthogonal(m: &Mat3) -> bool {
    m.iter().enumerate().all(|(i, a)| {
        m.iter().enumerate().all(|(j, b)| (dot(*a, *b) - if i == j { 1. } else { 0. }).abs() <= BASIS_TOLERANCE)
    })
}

// A construction-only index for coefficients shared across channels. The
// limits and basis stay with their own mapping, outside the shared arrays.
type Coefficients<'a> = (&'a [Mat3], &'a [Mat3]);
struct Pool<'a>(Vec<(Coefficients<'a>, Arc<[Mat3]>)>);

impl<'a> Pool<'a> {
    fn new(mappings: impl Iterator<Item = Channels<'a>>) -> Self {
        let mut keys: Vec<_> = mappings
            .flat_map(|m| [m.translation, m.scale.map(|(_, c)| c)])
            .flatten()
            .map(|c| (c.pose, c.lag))
            .collect();
        keys.sort_unstable_by(|a, b| a.partial_cmp(b).expect("validated coefficients"));
        keys.dedup();
        Self(
            keys.into_iter()
                .map(|(pose, lag)| {
                    let terms = pose.iter().chain(lag).copied().collect();
                    ((pose, lag), terms)
                })
                .collect(),
        )
    }

    fn channel(&self, t: Terms<'a>) -> Channel {
        let key = (t.pose, t.lag);
        let i = self
            .0
            .binary_search_by(|(k, _)| k.partial_cmp(&key).expect("validated coefficients"))
            .expect("every validated channel was indexed");
        Channel { terms: Arc::clone(&self.0[i].1), pose_len: t.pose.len(), limit: t.limit }
    }
}

#[derive(Clone, Copy, PartialEq, PartialOrd)]
struct Terms<'a> {
    pose: &'a [Mat3],
    lag: &'a [Mat3],
    limit: Vec3,
}

impl<'a> Terms<'a> {
    fn validate(map: Map<'a>, direction: Option<&Direction>, scaling: bool) -> Option<Self> {
        let n = 1 + usize::from(direction.is_some_and(|d| d.second.is_some()));
        if (map.pose.is_empty() && map.lag.is_empty())
            || (!map.pose.is_empty() && map.pose.len() != n)
            || (!map.lag.is_empty() && (map.lag.len() != n || direction.is_none_or(|d| d.lag_seconds.is_none())))
            || !map.limit.iter().all(|&x| x.is_finite() && x >= 0. && (!scaling || x < 1.))
            || !map.pose.iter().chain(map.lag).flatten().flatten().all(|x| x.abs() <= f64::MAX / MAP_HEADROOM)
        {
            return None;
        }
        Some(Self { pose: map.pose, lag: map.lag, limit: map.limit })
    }
}

#[derive(Clone, Copy, PartialEq, PartialOrd)]
struct Channels<'a> {
    translation: Option<Terms<'a>>,
    scale: Option<(Mat3, Terms<'a>)>,
}

impl<'a> Channels<'a> {
    fn own(self, pool: &Pool<'a>) -> Mapping {
        let same_map = self.scale.is_some_and(|(_, channel)| self.translation == Some(channel));
        let aligned = self.scale.is_none_or(|(basis, _)| basis == legato_math::IDENTITY3);
        Mapping {
            translation: self.translation.map(|c| pool.channel(c)),
            scale: self.scale.map(|(basis, c)| (basis, pool.channel(c))),
            same_map,
            aligned,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) struct TargetIndex {
    pub(super) binding: usize,
    pub(super) local: Option<usize>,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct SpringTarget {
    pub(super) bone: usize,
    pub(super) binding: usize,
}

#[derive(Clone, Debug)]
pub(super) struct Plan {
    pub(super) indices: Vec<Option<TargetIndex>>,
    pub(super) bindings: Vec<Binding>,
    pub(super) springs: Vec<SpringTarget>,
    pub(super) mappings: Vec<Mapping>,
}

// Histories and packed records keep directions first, then bends.
impl Driver {
    fn index(self, config: &Config<'_>) -> Option<usize> {
        match self {
            Self::Direction(i) => (i < config.directions.len()).then_some(i),
            Self::Bend(i) => (i < config.bends.len()).then(|| config.directions.len() + i),
        }
    }
}

fn compile(config: &Config<'_>) -> Result<Plan, ConfigError> {
    let Config { bones, directions, bends, targets, .. } = *config;
    let mut used = vec![false; directions.len() + bends.len()];
    let mut indices = vec![None; bones.len()];
    let mut pending = Vec::with_capacity(targets.len().min(bones.len()));
    for (i, t) in targets.iter().enumerate() {
        let err = ConfigError::Target(i);
        let driver = t.driver.index(config).ok_or(err)?;
        used[driver] = true;
        let d = directions.get(driver);
        let gated = d.is_some_and(|d| d.activation.is_some());
        if indices.get_mut(t.bone).ok_or(err)?.replace(i).is_some() {
            return Err(err);
        }
        let translation = match t.translation {
            Some(m) => Some(Terms::validate(m, d, false).ok_or(err)?),
            None => None,
        };
        let scale = match t.scale {
            Some(s) if orthogonal(&s.basis) => Some((s.basis, Terms::validate(s.map, d, true).ok_or(err)?)),
            Some(_) => return Err(err),
            None => None,
        };
        if translation.is_none() && scale.is_none() && (!gated || bones[t.bone].spring.is_none()) {
            return Err(err);
        }
        pending.push((Channels { translation, scale }, driver, t.bone));
    }
    if let Some(i) = used.iter().position(|u| !*u) {
        return Err(i.checked_sub(directions.len()).map_or(ConfigError::Direction(i), ConfigError::Bend));
    }

    // All coefficients are finite. Sorting by mapping and driver keeps
    // equal signed zeros together. Only the index below is in bone order.
    pending.sort_unstable_by(|a, b| a.partial_cmp(b).expect("validated finite coefficients"));
    let groups = pending.chunk_by(|a, b| a.0 == b.0);
    let pool = Pool::new(groups.clone().map(|group| group[0].0));
    let mut mappings = Vec::new();
    let mut bindings = Vec::new();
    for group in groups {
        let mapping = mappings.len();
        mappings.push(group[0].0.own(&pool));
        for shared in group.chunk_by(|a, b| a.1 == b.1) {
            let driver = shared[0].1;
            let gated = directions.get(driver).is_some_and(|d| d.activation.is_some());
            for &(_, _, bone) in shared {
                indices[bone] = Some(bindings.len());
            }
            bindings.push(Binding { driver, mapping, gated });
        }
    }
    // Bindings can be shared, but each spring has its own animated lever.
    let mut springs = Vec::new();
    let indices = indices
        .into_iter()
        .enumerate()
        .map(|(bone, index)| {
            let binding = index?;
            let local = bones[bone].spring.map(|_| {
                let slot = springs.len();
                springs.push(SpringTarget { bone, binding });
                slot
            });
            Some(TargetIndex { binding, local })
        })
        .collect();
    Ok(Plan { indices, bindings, mappings, springs })
}

impl Driven {
    /// Validate and own a driven definition. Only GPU preparation has a workgroup size limit.
    pub fn new(config: Config<'_>) -> Result<Self, ConfigError> {
        let soft = Soft::new(crate::soft::Config { bones: config.bones, limits: config.limits })
            .map_err(ConfigError::Spring)?;
        if config.targets.is_empty() {
            return Err(ConfigError::Empty);
        }
        let mut directions = config.directions.to_vec();
        let adds: std::collections::BTreeSet<_> = soft.additive_slots().collect();
        for (i, d) in directions.iter_mut().enumerate() {
            let err = ConfigError::Direction(i);
            if !d.valid() || d.slots().any(|slot| adds.contains(&slot)) {
                return Err(err);
            }
            for a in std::iter::once(&mut d.first).chain(&mut d.second) {
                a.bind = unit(a.bind).ok_or(err)?;
            }
        }
        let bend = |(i, b): (usize, &super::Bend)| {
            let sound = (0.0..std::f64::consts::PI).contains(&b.onset_radians)
                && b.points.iter().all(|p| !adds.contains(&p.slot) && p.bind.into_iter().all(f64::is_finite));
            sound.then(|| BendSource { points: b.points, cutoff: b.onset_radians.cos() }).ok_or(ConfigError::Bend(i))
        };
        let bends = config.bends.iter().enumerate().map(bend).collect::<Result<Vec<_>, _>>()?;
        let last_source = source_slots(&directions, &bends).max().ok_or(ConfigError::Empty)?;
        let batches = signal::Batch::plan(&directions);
        let plan = compile(&config)?;
        let layout = super::Layout::select(&soft, &plan);
        Ok(Self { soft, layout, directions, bends, batches, plan, last_source })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Limits,
        soft::{
            Bone,
            driven::{Axis, Target},
        },
    };

    #[test]
    fn interleaved_targets_share_maps_but_keep_driver_histories_separate() {
        let bone = Bone { slot: 0, joint: [0.; 3], tip: [1., 0., 0.], after: None, spring: None, adds: None };
        let bones = [0, 1, 2, 3, 4].map(|slot| Bone { slot, ..bone });
        let direction = Direction {
            reference: 0,
            first: Axis { slot: 1, bind: [0., 1., 0.] },
            second: None,
            lag_seconds: None,
            activation: None,
        };
        let map = Map { pose: &[legato_math::IDENTITY3], lag: &[], limit: [0.1; 3] };
        let targets = [0, 1, 2, 3, 4].map(|bone| Target {
            bone,
            driver: Driver::Direction(usize::from(bone == 4)),
            translation: Some(if bone % 2 == 0 { map } else { Map { limit: [0.2; 3], ..map } }),
            scale: None,
        });
        let limits = Limits { gap: 0.1, jump: 1. };
        let directions = [direction; 2];
        let plan =
            compile(&Config { bones: &bones, limits, directions: &directions, bends: &[], targets: &targets }).unwrap();
        assert_eq!(plan.mappings.len(), 2);
        let channels = [0, 1].map(|i| plan.mappings[i].translation.as_ref().unwrap());
        assert_ne!(channels[0].limit, channels[1].limit);
        assert!(Arc::ptr_eq(&channels[0].terms, &channels[1].terms));
        assert_eq!(plan.bindings.len(), 3);
        assert_eq!(plan.indices[0], plan.indices[2]);
        assert_eq!(plan.indices[1], plan.indices[3]);
        assert_ne!(plan.indices[0], plan.indices[4]);
    }

    #[test]
    fn matched_translation_and_scale_share_coefficients_but_keep_their_limits() {
        let terms = Terms { pose: &[legato_math::IDENTITY3], lag: &[], limit: [0.1; 3] };
        for limit in [terms.limit, [0.2; 3]] {
            let channels =
                Channels { translation: Some(terms), scale: Some((legato_math::IDENTITY3, Terms { limit, ..terms })) };
            let pool = Pool::new(std::iter::once(channels));
            let map = channels.own(&pool);
            let t = map.translation.unwrap();
            let (_, s) = map.scale.unwrap();
            assert!(Arc::ptr_eq(&t.terms, &s.terms));
            assert_eq!(map.same_map, limit == terms.limit);
        }
    }
}
