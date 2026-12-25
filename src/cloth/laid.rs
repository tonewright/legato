// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! A smooth field distributes the contact corrections of articulated colliders across cloth points.
//! Segment tests run in groups of four. The number of groups and joints is independent of SIMD width.

use super::Bone;
use super::ring::Hoop;
use crate::collision::{Collider, DrapeError};
use crate::slot::enabled;
use legato_math::lanes::Four;
use legato_math::{Affine, Mat3, Vec3, add, cross, dot, mat_mul, mat_vec, norm, scale, sub, unit};

// The push-outs are solved one after another over the whole cloth, each spread to every bone at once, a round going half
// the way to what each asks. Whole ones chase each other round a high kick, where a leg moving by a hair threw a hem by
// centimetres; fewer rounds leave the cloth hovering, as the first points ask for what the next ones do too.
const ROUNDS: usize = 3;
// How much of a unit's move a tip wants back toward its swing, beside 1 for each neighbour it wants to move with: enough
// that a cloth stands where it swung a few strands past what pushes it.
const BACK: f64 = 0.02;
// Past these many radii beside a leg's axis, a point the leg swept past is no longer taken with it, from the first to
// the second.
const BESIDE: (f64, f64) = (0.9, 1.8);
// A point is carried along with the leg by the share its depth is of its depth and this many radii: a graze pushes it
// straight out, a leg swung through it takes it along. The farther off the leg it rests, in the leg's radii, the less,
// by the square: a wide hem taken along with a heel kicked up behind it caved in to the knee.
const TAKEN: f64 = 2.0;
// In lengths of the limb: how far behind the hip and the knee their limb still takes a point whole, as a seat's thigh
// turns away from the cloth behind it, over how much more it lets go of twice that, and how far past its end it holds a
// strand hanging off it, let go over the last half.
const BEHIND: [f64; 2] = [0.4, 0.15];
const LET_GO: f64 = 0.1;
const PAST: f64 = 1.8;
const LAST: f64 = 0.5;
// Also in lengths: a point resting this far off a limb's ends is not its own, and one this near a knee is the knee's too.
const ENDS: f64 = 0.15;
const JOINT_REACH: f64 = 0.35;
// A joint pushes along the bisector of its adjacent segments, extending the contact by this many radii.
const WIDER: f64 = 0.7;

#[derive(Clone, Copy, Debug)]
struct Turned {
    skin: Affine,
    back: Affine,
    next: Option<Mat3>,
}

type Undone = [[Four; 4]; 3];

#[derive(Clone, Debug, Default)]
pub(super) struct Room {
    moved: Vec<[Four; 3]>,
    pushed: Vec<Vec3>,
    bases: Vec<Vec3>,
    poses: Vec<Option<Turned>>,
    undone: Vec<Undone>,
    masks: Vec<u32>,
}

#[derive(Clone, Debug)]
struct Chain {
    links: std::ops::Range<usize>,
}

#[derive(Clone, Debug)]
struct Link {
    slot: usize,
    limb: Limb,
    radii: [f64; 3],
    behind: f64,
}

#[derive(Clone, Debug)]
pub(super) struct Laid {
    chains: Vec<Chain>,
    links: Vec<Link>,
    bones: Vec<usize>,
    points: Vec<Point>,
    meets: Vec<Meets>,
    walls: Vec<Wall>,
    rounds: Vec<Round>,
    gives: Vec<Four>,
    lanes: usize,
}

#[derive(Clone, Debug)]
struct Point {
    of: [(usize, bool); 4],
    count: usize,
    rest: Vec3,
    own: f64,
}

#[derive(Clone, Copy, Debug)]
struct Meets {
    point: usize,
    link: usize,
    contact: Contact,
}

#[derive(Clone, Copy, Debug)]
enum Contact {
    Segment(Side),
    Joint { upper: Vec3, lower: Vec3, high: f64, share: f64 },
}

#[derive(Clone, Copy, Debug)]
struct Side {
    out: Vec3,
    high: f64,
    radius: f64,
    along: f64,
    close: f64,
}

// A strand resting on a leg meets it only once it has sunk by this much of its way out, or a still body's rounding would
// have it met every frame.
const SNUG: f64 = 0.998;

#[derive(Clone, Copy, Debug)]
struct Wall {
    out: [Four; 3],
    high: Four,
    wide: Four,
    flat: Four,
    joints: u32,
}

#[derive(Clone, Copy, Debug)]
struct Round {
    axis: [Four; 3],
    past: Four,
    behind: Four,
}

type Limb = (Vec3, Vec3, f64);

fn eased(share: f64) -> f64 {
    let s = share.clamp(0.0, 1.0);
    s * s * (3.0 - 2.0 * s)
}

impl Collider {
    fn links(&self, out: &mut Vec<Link>) -> bool {
        let n = self.slots.len();
        if n == 0
            || self.at.len() != n + 1
            || self.radii.len() != 2 * n + 1
            || self.radii.iter().any(|&r| !r.is_finite() || r <= 0.0)
        {
            return false;
        }
        for (i, &slot) in self.slots.iter().enumerate() {
            let from = self.at[i];
            let diff = sub(self.at[i + 1], from);
            let Some(axis) = unit(diff) else { return false };
            let radii = [self.radii[2 * i], self.radii[2 * i + 1], self.radii[2 * i + 2]];
            out.push(Link { slot, limb: (from, axis, norm(diff)), radii, behind: BEHIND[usize::from(i != 0)] });
        }
        true
    }
}

impl Link {
    fn side(&self, rest: Vec3) -> Option<(Side, f64)> {
        let (from, axis, long) = self.limb;
        let off = sub(rest, from);
        let t = dot(off, axis) / long;
        let out = sub(off, scale(axis, dot(off, axis)));
        let at = t.clamp(0.0, 1.0) * 2.0;
        let [a, b, c] = self.radii;
        let radius = if at < 1.0 { a + (b - a) * at } else { b + (c - b) * (at - 1.0) };
        let (off, along) = (norm(out), 1.0 - (-t).max(t - 1.0).max(0.0) / ENDS);
        Some((
            Side {
                out: unit(out)?,
                high: radius.min(SNUG * off),
                radius,
                along: along.max(0.0),
                close: (radius / off).min(1.0).powi(2),
            },
            t,
        ))
    }
}

fn pushed(link: &Link, side: &Side, rest: Vec3, x: Vec3) -> Vec3 {
    let (from, axis, long) = link.limb;
    let off = sub(x, from);
    let up = dot(off, side.out);
    if up >= side.high {
        return [0.0; 3];
    }
    let along = dot(off, axis);
    let aside = norm(sub(sub(off, scale(axis, along)), scale(side.out, up))) / side.radius;
    let need = side.high * (1.0 - aside * aside).max(0.0).sqrt() - up;
    let behind = link.behind;
    let t = along / long;
    let within = ((t + 2.0 * behind + LET_GO) / (behind + LET_GO)).min((PAST - t) / LAST).clamp(0.0, 1.0);
    let share = side.along * within * eased((BESIDE.1 - aside) / (BESIDE.1 - BESIDE.0));
    if need <= 0.0 || share <= 0.0 {
        return [0.0; 3];
    }
    let carried = sub(rest, x);
    let across = sub(carried, scale(side.out, dot(carried, side.out)));
    scale(add(scale(side.out, need), scale(across, side.close * need / (need + TAKEN * side.radius))), share)
}

impl Point {
    fn moved(&self, moved: &[[Four; 3]]) -> Vec3 {
        let mut out = [0.0; 3];
        for &(k, _) in self.of[..self.count].iter().filter(|q| !q.1) {
            let lane = &moved[k / 4];
            (0..3).for_each(|i| out[i] += f64::from(lane[i].each()[k % 4]));
        }
        scale(out, 1.0 / self.count as f64)
    }
}

fn four(links: &[Link], none: f64, of: impl Fn(usize, &Link) -> f64) -> Four {
    Four::of(std::array::from_fn(|i| links.get(i).map_or(none, |link| of(i, link)) as f32))
}

impl Round {
    fn of(links: &[Link]) -> Self {
        Self {
            axis: std::array::from_fn(|c| four(links, 0.0, |_, link| link.limb.1[c])),
            past: four(links, 0.0, |_, link| PAST * link.limb.2),
            behind: four(links, 0.0, |_, link| (2.0 * link.behind + LET_GO) * link.limb.2),
        }
    }

    // The low four bits select segments, the next four select their end joints.
    #[inline(always)]
    fn meets(&self, wall: &Wall, undone: &Undone, x: Vec3) -> u32 {
        let x = x.map(|c| Four::all(c as f32));
        let off = undone.map(|row| row[0] * x[0] + row[1] * x[1] + row[2] * x[2] + row[3]);
        let over = |way: &[Four; 3]| off[0] * way[0] + off[1] * way[1] + off[2] * way[2];
        let up = over(&wall.out);
        let under = up.below(wall.high);
        if under == 0 {
            return wall.joints << 4;
        }
        let along = over(&self.axis);
        let beside = over(&off) - along * along - up * up;
        let far = wall.wide * Four::all((BESIDE.1 * BESIDE.1) as f32);
        let bound = far + (wall.wide - up * up * wall.flat - far).over(up, 0.0);
        let by = under & beside.below(bound) & along.below(self.past) & (Four::ZERO - along).below(self.behind);
        by | wall.joints << 4
    }
}

impl Laid {
    pub(super) fn over(
        all: &[Bone],
        colliders: &[Collider],
        roots: &[usize],
        hoops: &[Hoop],
    ) -> Result<Laid, DrapeError> {
        let mut selected = vec![false; all.len()];
        for &root in roots {
            selected[root] = true;
        }
        let bones: Vec<usize> = (0..all.len()).filter(|&k| selected[all[k].root]).collect();
        let place = |k: usize| bones.binary_search(&k).ok();
        let parent: Vec<Option<usize>> = bones.iter().map(|&k| all[k].after.and_then(place)).collect();
        let sides: Vec<(usize, usize)> = hoops.iter().filter_map(|h| Some((place(h.0)?, place(h.1)?))).collect();
        let n = bones.len();
        let mut links = Vec::new();
        let mut chains = Vec::new();
        for (index, collider) in colliders.iter().enumerate() {
            let start = links.len();
            if !collider.links(&mut links) {
                return Err(DrapeError::InvalidCollider(index));
            }
            chains.push(Chain { links: start..links.len() });
        }
        let rounds: Vec<_> = links.chunks(4).map(Round::of).collect();
        let square = n.checked_mul(n).ok_or(DrapeError::TooLarge)?;
        let mut stiff: Vec<f64> = Vec::new();
        stiff.try_reserve_exact(square).map_err(|_| DrapeError::TooLarge)?;
        stiff.resize(square, 0.0);
        let mut ties = |a: usize, b: Option<usize>, by: f64| {
            stiff[a * n + a] += by;
            if let Some(b) = b {
                stiff[b * n + b] += by;
                stiff[a * n + b] -= by;
                stiff[b * n + a] -= by;
            }
        };
        for (k, &above) in parent.iter().enumerate() {
            ties(k, above, 1.0);
            ties(k, None, BACK);
        }
        sides.iter().for_each(|&(a, b)| ties(a, Some(b), 1.0));
        let soft = inverted(stiff, n);
        let mut held: Vec<Vec<(usize, bool)>> = (0..n).map(|k| vec![(k, false)]).collect();
        let above = |k: usize| parent[k].map_or((k, true), |p| (p, false));
        held.extend(sides.iter().map(|&(a, b)| vec![(a, false), (b, false), above(a), above(b)]));
        held.extend(
            sides.iter().filter(|(a, _)| !parent.contains(&Some(*a))).map(|&(a, b)| vec![(a, false), (b, false)]),
        );
        held.extend(
            (0..n).filter(|&k| !sides.iter().any(|s| s.0 == k || s.1 == k)).map(|k| vec![(k, false), above(k)]),
        );
        let lanes = n.div_ceil(4);
        let mut walls: Vec<Wall> = Vec::new();
        let mut gives: Vec<Four> = Vec::new();
        walls
            .try_reserve_exact(held.len().checked_mul(rounds.len()).ok_or(DrapeError::TooLarge)?)
            .map_err(|_| DrapeError::TooLarge)?;
        gives
            .try_reserve_exact(held.len().checked_mul(lanes).ok_or(DrapeError::TooLarge)?)
            .map_err(|_| DrapeError::TooLarge)?;
        let (mut points, mut meets) = (Vec::with_capacity(held.len()), Vec::new());
        let mut surfaces: Vec<Option<(Side, f64)>> = Vec::with_capacity(links.len());
        let mut joints = vec![0u32; rounds.len()];
        for (at, of) in held.iter().enumerate() {
            let share = 1.0 / of.len() as f64;
            let moves = |i: usize| of.iter().filter(|q| !q.1).map(|q| share * soft[i * n + q.0]).sum::<f64>();
            let place = |&(k, joint): &(usize, bool)| if joint { all[bones[k]].joint } else { all[bones[k]].tip };
            let rest = scale(of.iter().map(place).fold([0.0; 3], add), share);
            gives.extend(
                (0..lanes).map(|l| {
                    Four::of(std::array::from_fn(|i| if l * 4 + i < n { moves(l * 4 + i) as f32 } else { 0.0 }))
                }),
            );
            let own = of.iter().filter(|q| !q.1).map(|q| share * moves(q.0)).sum();
            points.push(Point {
                of: std::array::from_fn(|i| of.get(i).copied().unwrap_or_default()),
                count: of.len(),
                rest,
                own,
            });
            surfaces.clear();
            surfaces.extend(links.iter().map(|link| link.side(rest)));
            joints.fill(0);
            for chain in &chains {
                for link in chain.links.clone() {
                    if let Some((side, _)) = surfaces[link].filter(|(s, _)| s.along > 0.0) {
                        meets.push(Meets { point: at, link, contact: Contact::Segment(side) });
                    }
                }
                for link in chain.links.start..chain.links.end - 1 {
                    let (Some((upper, t)), Some((lower, _))) = (surfaces[link], surfaces[link + 1]) else { continue };
                    let close = 1.0 - (t - 1.0).abs() / JOINT_REACH;
                    if close > 0.0 {
                        let contact = Contact::Joint {
                            upper: upper.out,
                            lower: lower.out,
                            high: upper.high,
                            share: (2.0 * close).min(1.0),
                        };
                        meets.push(Meets { point: at, link, contact });
                        joints[link / 4] |= 1 << (link % 4);
                    }
                }
            }
            for (batch, group) in links.chunks(4).enumerate() {
                let side = |none: f64, of: &dyn Fn(Side) -> f64| {
                    four(group, none, |i, _| {
                        surfaces[batch * 4 + i].filter(|(s, _)| s.along > 0.0).map_or(none, |(s, _)| of(s))
                    })
                };
                walls.push(Wall {
                    out: std::array::from_fn(|c| side(0.0, &|s| s.out[c])),
                    high: side(f64::MIN, &|s| s.high),
                    wide: side(0.0, &|s| s.radius * s.radius),
                    flat: side(0.0, &|s| (s.radius / s.high).powi(2)),
                    joints: joints[batch],
                });
            }
        }
        if meets.is_empty() {
            return Err(DrapeError::NoContacts);
        }
        Ok(Laid { chains, links, walls, rounds, bones, points, meets, gives, lanes })
    }

    pub(super) fn slots<'a>(&'a self, mask: Option<&'a [u64]>) -> impl Iterator<Item = usize> + 'a {
        self.chains
            .iter()
            .enumerate()
            .filter(move |(i, _)| enabled(mask, *i))
            .flat_map(move |(_, chain)| &self.links[chain.links.clone()])
            .map(|link| link.slot)
    }

    pub(super) fn room(&self) -> Room {
        Room {
            moved: Vec::with_capacity(self.lanes),
            pushed: Vec::with_capacity(self.points.len()),
            bases: Vec::with_capacity(self.points.len()),
            poses: Vec::with_capacity(self.links.len()),
            undone: Vec::with_capacity(self.rounds.len()),
            masks: Vec::with_capacity(self.rounds.len()),
        }
    }

    fn pose_chain(&self, chain: &Chain, skin: &dyn Fn(usize) -> Affine, out: &mut [Option<Turned>]) -> Option<()> {
        let start = chain.links.start;
        let first = &self.links[start];
        let anchor = skin(first.slot);
        let [a, b, c] = anchor.m;
        let size = dot(cross(a, b), c).abs().cbrt();
        let mut current = anchor;
        for i in chain.links.clone() {
            let back = current.inverse()?;
            let mut pose = Turned { skin: current, back, next: None };
            if i + 1 < chain.links.end {
                let link = &self.links[i + 1];
                let next = skin(link.slot);
                let joint = link.limb.0;
                if norm(sub(current.apply(joint), next.apply(joint))) > size * link.radii[0] {
                    return None;
                }
                pose.next = Some(mat_mul(&back.m, &next.m));
                current = next;
            }
            out[i] = Some(pose);
        }
        Some(())
    }

    pub(super) fn lay(
        &self,
        mask: Option<&[u64]>,
        skin: &dyn Fn(usize) -> Affine,
        joints: &[Vec3],
        tips: &mut [Vec3],
        room: &mut Room,
    ) {
        let Room { moved, pushed: held, bases, poses, undone, masks } = room;
        poses.resize(self.links.len(), None);
        for (i, chain) in self.chains.iter().enumerate() {
            if !enabled(mask, i) || self.pose_chain(chain, skin, poses).is_none() {
                poses[chain.links.clone()].fill(None);
            }
        }
        undone.clear();
        undone.extend(self.links.chunks(4).zip(poses.chunks(4)).map(|(links, poses)| Self::undone(links, poses)));
        masks.resize(self.rounds.len(), 0);
        moved.clear();
        moved.resize(self.lanes, [Four::ZERO; 3]);
        held.clear();
        held.resize(self.points.len(), [0.0; 3]);
        bases.clear();
        bases.extend(self.points.iter().map(|p| {
            let place = |&(k, joint): &(usize, bool)| if joint { joints[self.bones[k]] } else { tips[self.bones[k]] };
            scale(p.of[..p.count].iter().map(place).fold([0.0; 3], add), 1.0 / p.count as f64)
        }));
        let mut any = false;
        for _ in 0..ROUNDS {
            for one in self.meets.chunk_by(|a, b| a.point == b.point) {
                let at = one[0].point;
                let p = &self.points[at];
                let x = if any { add(sub(bases[at], scale(held[at], p.own)), p.moved(moved)) } else { bases[at] };
                let mut hit = false;
                for (i, round) in self.rounds.iter().enumerate() {
                    masks[i] = round.meets(&self.walls[at * self.rounds.len() + i], &undone[i], x);
                    hit |= masks[i] != 0;
                }
                if !hit && held[at] == [0.0; 3] {
                    continue;
                }
                let mut out = [0.0; 3];
                if hit {
                    for m in one {
                        let Some(turned) = &poses[m.link] else { continue };
                        let bit = m.link % 4 + if matches!(m.contact, Contact::Joint { .. }) { 4 } else { 0 };
                        if out == [0.0; 3] && masks[m.link / 4] & (1 << bit) == 0 {
                            continue;
                        }
                        out = add(out, self.met(m, turned, p.rest, add(x, out)));
                    }
                }
                let more = scale(sub(scale(out, 1.0 / p.own), held[at]), 0.5);
                if more == [0.0; 3] {
                    continue;
                }
                (held[at], any) = (add(held[at], more), true);
                let gives = &self.gives[at * self.lanes..(at + 1) * self.lanes];
                let by = more.map(|c| Four::all(c as f32));
                for (moved, &g) in moved.iter_mut().zip(gives) {
                    *moved = [moved[0] + g * by[0], moved[1] + g * by[1], moved[2] + g * by[2]];
                }
            }
            if !any {
                return;
            }
        }
        for (k, &bone) in self.bones.iter().enumerate() {
            tips[bone] = add(tips[bone], std::array::from_fn(|i| f64::from(moved[k / 4][i].each()[k % 4])));
        }
    }

    fn undone(links: &[Link], poses: &[Option<Turned>]) -> Undone {
        let mut out = [[[0.0; 4]; 4]; 3];
        for (i, pose) in poses.iter().enumerate() {
            let Some(Turned { back, .. }) = pose else { continue };
            let at = links[i].limb.0;
            for (r, row) in out.iter_mut().enumerate() {
                (0..3).for_each(|c| row[c][i] = back.m[r][c] as f32);
                row[3][i] = (back.t[r] - at[r]) as f32;
            }
        }
        out.map(|row| row.map(Four::of))
    }

    fn met(&self, m: &Meets, turned: &Turned, rest: Vec3, x: Vec3) -> Vec3 {
        let local = turned.back.apply(x);
        let (upper, lower, high, share) = match m.contact {
            Contact::Segment(side) => {
                let by = pushed(&self.links[m.link], &side, rest, local);
                return mat_vec(&turned.skin.m, by);
            }
            Contact::Joint { upper, lower, high, share } => (upper, lower, high, share),
        };
        let Some(next) = &turned.next else { return [0.0; 3] };
        let joint = &self.links[m.link + 1];
        let off = sub(local, joint.limb.0);
        let way = add(upper, mat_vec(next, lower));
        let (up, long) = (dot(off, way), dot(way, way));
        if up >= 0.0 && up * up >= high * high * long || long < 1e-12 {
            return [0.0; 3];
        }
        let long = long.sqrt();
        let (way, up) = (scale(way, 1.0 / long), up / long);
        let aside = norm(sub(off, scale(way, up))) / joint.radii[0];
        let by = scale(way, (high - up) * share * eased(long) * eased(BESIDE.1 + WIDER - aside));
        mat_vec(&turned.skin.m, by)
    }
}

fn inverted(mut a: Vec<f64>, n: usize) -> Vec<f64> {
    for p in 0..n {
        let by = 1.0 / a[p * n + p];
        let row: Vec<f64> = (0..n).map(|c| if c == p { by } else { a[p * n + c] * by }).collect();
        for (r, line) in a.chunks_exact_mut(n).enumerate() {
            if r == p {
                line.copy_from_slice(&row);
                continue;
            }
            let own = std::mem::take(&mut line[p]);
            if own != 0.0 {
                line.iter_mut().zip(&row).for_each(|(v, by)| *v -= own * by);
            }
        }
    }
    a
}

#[cfg(test)]
#[path = "laid_tests.rs"]
mod tests;
