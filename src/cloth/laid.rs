// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Cloth hanging around legs laid over them once a frame, after it has swung: every tip moves by
//! one smooth field over the whole cloth, the least that keeps each point on the side of each leg it hangs on at rest.

use super::ring::Hoop;
use super::{Bone, Leg};
use crate::linear::{add, cross, dot, mat_mul, mat_vec, norm, scale, sub, unit, Affine, Mat3, Vec3};
use crate::linear::lanes::Four;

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
const KNEE: f64 = 0.35;
// A knee's way out is halfway between its limbs', so it reaches this many radii further to each side than one limb.
const WIDER: f64 = 0.7;

#[derive(Clone, Copy)]
struct Turned {
    skins: [Affine; 2],
    backs: [Affine; 2],
    lower: Mat3,
}

type Undone = [[Four; 4]; 3];

#[derive(Clone, Debug, Default)]
pub(super) struct Room {
    moved: Vec<[Four; 3]>,
    pushed: Vec<Vec3>,
    bases: Vec<Vec3>,
}

#[derive(Clone, Debug)]
pub(super) struct Laid {
    legs: Vec<Leg>,
    limbs: Vec<[Limb; 2]>,
    hangs: Vec<Vec<(usize, f64)>>,
    bones: Vec<usize>,
    points: Vec<Point>,
    meets: Vec<Meets>,
    walls: Vec<Wall>,
    round: Round,
    gives: Vec<Four>,
    lanes: usize,
}

#[derive(Clone, Debug)]
struct Point {
    of: [(u16, bool); 4],
    count: usize,
    rest: Vec3,
    own: f64,
}

#[derive(Clone, Copy, Debug)]
struct Meets {
    point: u32,
    leg: u32,
    near: [Option<Side>; 2],
    knee: Option<(Vec3, Vec3, f64, f64)>,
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
    knees: u32,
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

impl Leg {
    fn limb(&self, k: usize) -> Limb {
        let way = sub(self.at[k + 1], self.at[k]);
        let long = norm(way).max(1e-9);
        (self.at[k], scale(way, 1.0 / long), long)
    }

    fn side(&self, k: usize, rest: Vec3) -> Option<(Side, f64)> {
        let (from, axis, long) = self.limb(k);
        let off = sub(rest, from);
        let t = dot(off, axis) / long;
        let out = sub(off, scale(axis, dot(off, axis)));
        let at = t.clamp(0.0, 1.0) * 2.0;
        let (a, b, c) = (self.radii[2 * k], self.radii[2 * k + 1], self.radii[2 * k + 2]);
        let radius = if at < 1.0 { a + (b - a) * at } else { b + (c - b) * (at - 1.0) };
        let (off, along) = (norm(out), 1.0 - (-t).max(t - 1.0).max(0.0) / ENDS);
        Some((Side { out: unit(out)?, high: radius.min(SNUG * off), radius, along: along.max(0.0), close: (radius / off).min(1.0).powi(2) }, t))
    }

    fn meets(&self, leg: usize, point: usize, rest: Vec3) -> Option<Meets> {
        let (upper, t) = self.side(0, rest)?;
        let (lower, _) = self.side(1, rest)?;
        let near = [upper, lower].map(|s| (s.along > 0.0).then_some(s));
        let close = 1.0 - (t - 1.0).abs() / KNEE;
        let knee = (close > 0.0).then(|| (upper.out, lower.out, upper.high, (2.0 * close).min(1.0)));
        (near[0].is_some() || near[1].is_some() || knee.is_some()).then_some(Meets { point: point as u32, leg: leg as u32, near, knee })
    }
}

fn pushed(&(from, axis, long): &Limb, k: usize, side: &Side, rest: Vec3, x: Vec3) -> Vec3 {
    let off = sub(x, from);
    let up = dot(off, side.out);
    if up >= side.high {
        return [0.0; 3];
    }
    let along = dot(off, axis);
    let aside = norm(sub(sub(off, scale(axis, along)), scale(side.out, up))) / side.radius;
    let need = side.high * (1.0 - aside * aside).max(0.0).sqrt() - up;
    let behind = BEHIND[k];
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
            let lane = &moved[usize::from(k) / 4];
            (0..3).for_each(|i| out[i] += f64::from(lane[i].each()[usize::from(k) % 4]));
        }
        scale(out, 1.0 / self.count as f64)
    }
}

fn four(legs: &[Leg], none: f64, of: impl Fn(usize, usize) -> f64) -> Four {
    Four::of(std::array::from_fn(|i| if i / 2 < legs.len() { of(i / 2, i % 2) as f32 } else { none as f32 }))
}

impl Round {
    fn of(legs: &[Leg]) -> Round {
        let long = |l: usize, k: usize| legs[l].limb(k).2;
        Round {
            axis: std::array::from_fn(|c| four(legs, 0.0, |l, k| legs[l].limb(k).1[c])),
            past: four(legs, 0.0, |l, k| PAST * long(l, k)),
            behind: four(legs, 0.0, |l, k| (2.0 * BEHIND[k] + LET_GO) * long(l, k)),
        }
    }

    // A bit for each limb that pushes a point at `x`, and four above for each whose knee may. Each bound is where a push
    // fades to none, so what a single's rounding tells wrong moves nothing.
    #[inline(always)]
    fn meets(&self, wall: &Wall, undone: &Undone, x: Vec3) -> u32 {
        let x = x.map(|c| Four::all(c as f32));
        let off = undone.map(|row| row[0] * x[0] + row[1] * x[1] + row[2] * x[2] + row[3]);
        let over = |way: &[Four; 3]| off[0] * way[0] + off[1] * way[1] + off[2] * way[2];
        let up = over(&wall.out);
        let under = up.below(wall.high);
        if under == 0 {
            return wall.knees << 4;
        }
        let along = over(&self.axis);
        let beside = over(&off) - along * along - up * up;
        let far = wall.wide * Four::all((BESIDE.1 * BESIDE.1) as f32);
        let bound = far + (wall.wide - up * up * wall.flat - far).over(up, 0.0);
        let by = under & beside.below(bound) & along.below(self.past) & (Four::ZERO - along).below(self.behind);
        by | wall.knees << 4
    }
}

impl Laid {
    pub(super) fn over(all: &[Bone], legs: &[Leg], roots: &[usize], hoops: &[Hoop]) -> Option<Laid> {
        let bones: Vec<usize> = (0..all.len()).filter(|&k| roots.contains(&all[k].root)).collect();
        let place = |k: usize| bones.binary_search(&k).ok();
        let parent: Vec<Option<usize>> = bones.iter().map(|&k| all[k].after.and_then(place)).collect();
        let sides: Vec<(usize, usize)> = hoops.iter().filter_map(|h| Some((place(h.0)?, place(h.1)?))).collect();
        let n = bones.len();
        if n == 0 || legs.is_empty() || legs.len() > LEGS {
            return None;
        }
        let mut stiff = vec![0.0; n * n];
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
        held.extend(sides.iter().filter(|(a, _)| !parent.contains(&Some(*a))).map(|&(a, b)| vec![(a, false), (b, false)]));
        held.extend((0..n).filter(|&k| !sides.iter().any(|s| s.0 == k || s.1 == k)).map(|k| vec![(k, false), above(k)]));
        let hangs = legs.iter().map(|l| bones.iter().filter(|&&k| all[k].root == k).map(|&k| (k, norm(sub(l.at[0], all[k].joint)))).collect()).collect();
        let lanes = n.div_ceil(4);
        let mut walls = Vec::with_capacity(held.len());
        let (mut points, mut gives, mut meets) = (Vec::with_capacity(held.len()), Vec::with_capacity(held.len() * lanes), Vec::new());
        for (at, of) in held.iter().enumerate() {
            let share = 1.0 / of.len() as f64;
            let moves = |i: usize| of.iter().filter(|q| !q.1).map(|q| share * soft[i * n + q.0]).sum::<f64>();
            let place = |&(k, joint): &(usize, bool)| if joint { all[bones[k]].joint } else { all[bones[k]].tip };
            let rest = scale(of.iter().map(place).fold([0.0; 3], add), share);
            gives.extend((0..lanes).map(|l| Four::of(std::array::from_fn(|i| if l * 4 + i < n { moves(l * 4 + i) as f32 } else { 0.0 }))));
            let own = of.iter().filter(|q| !q.1).map(|q| share * moves(q.0)).sum();
            points.push(Point { of: std::array::from_fn(|i| of.get(i).map_or((0, false), |q| (q.0 as u16, q.1))), count: of.len(), rest, own });
            let met: Vec<Option<Meets>> = legs.iter().enumerate().map(|(l, leg)| leg.meets(l, at, rest)).collect();
            let side = |none: f64, of: &dyn Fn(Side) -> f64| four(legs, none, |l, k| met[l].and_then(|m| m.near[k]).map_or(none, of));
            walls.push(Wall {
                out: std::array::from_fn(|c| side(0.0, &|s| s.out[c])),
                high: side(f64::MIN, &|s| s.high),
                wide: side(0.0, &|s| s.radius * s.radius),
                flat: side(0.0, &|s| (s.radius / s.high).powi(2)),
                knees: met.iter().enumerate().filter(|m| m.1.is_some_and(|m| m.knee.is_some())).map(|(l, _)| 0b11 << (2 * l)).sum(),
            });
            meets.extend(met.into_iter().flatten());
        }
        (!meets.is_empty()).then(|| Laid { legs: legs.to_vec(), limbs: legs.iter().map(|l| [l.limb(0), l.limb(1)]).collect(), hangs, walls, round: Round::of(legs), bones, points, meets, gives, lanes })
    }

    pub(super) fn slots(&self) -> impl Iterator<Item = usize> + '_ {
        self.legs.iter().flat_map(|l| l.slots)
    }

    pub(super) fn room(&self) -> Room {
        Room { moved: Vec::with_capacity(self.lanes), pushed: Vec::with_capacity(self.points.len()), bases: Vec::with_capacity(self.points.len()) }
    }

    // A part the caller stops posing leaves its bones where they last stood, and a leg of it would push the cloth from
    // there: a leg counts only while its calf meets its thigh at the knee and its hip stands about as far from most
    // strands' joints as at rest, which a bent back changes by half at most.
    fn turned(&self, leg: usize, skin: &dyn Fn(usize) -> Affine, joints: &[Vec3]) -> Option<Turned> {
        let (leg, hangs) = (&self.legs[leg], &self.hangs[leg]);
        let skins = leg.slots.map(skin);
        let [a, b, c] = skins[0].m;
        let size = dot(cross(a, b), c).abs().cbrt();
        let apart = |a: Vec3, b: Vec3| norm(sub(a, b));
        let hip = skins[0].apply(leg.at[0]);
        let here = |&&(joint, far): &&(usize, f64)| (apart(hip, joints[joint]) - size * far).abs() <= size * (leg.radii[0] + 0.5 * far);
        if apart(skins[0].apply(leg.at[1]), skins[1].apply(leg.at[1])) > size * leg.radii[2] || 2 * hangs.iter().filter(here).count() < hangs.len() {
            return None;
        }
        let backs = [skins[0].inverse()?, skins[1].inverse()?];
        Some(Turned { skins, backs, lower: mat_mul(&backs[0].m, &skins[1].m) })
    }

    pub(super) fn lay(&self, skin: &dyn Fn(usize) -> Affine, joints: &[Vec3], tips: &mut [Vec3], room: &mut Room) {
        let mut legs = [None; LEGS];
        for (l, leg) in legs.iter_mut().enumerate().take(self.legs.len()) {
            *leg = self.turned(l, skin, joints);
        }
        let undone = self.undone(&legs);
        let Room { moved, pushed: held, bases } = room;
        moved.clear();
        moved.resize(self.lanes, [Four::ZERO; 3]);
        held.clear();
        held.resize(self.points.len(), [0.0; 3]);
        bases.clear();
        bases.extend(self.points.iter().map(|p| {
            let place = |&(k, joint): &(u16, bool)| if joint { joints[self.bones[usize::from(k)]] } else { tips[self.bones[usize::from(k)]] };
            scale(p.of[..p.count].iter().map(place).fold([0.0; 3], add), 1.0 / p.count as f64)
        }));
        let mut any = false;
        for _ in 0..ROUNDS {
            for one in self.meets.chunk_by(|a, b| a.point == b.point) {
                let at = one[0].point as usize;
                let p = &self.points[at];
                let x = if any { add(sub(bases[at], scale(held[at], p.own)), p.moved(moved)) } else { bases[at] };
                let by = self.round.meets(&self.walls[at], &undone, x);
                if by == 0 && held[at] == [0.0; 3] {
                    continue;
                }
                let mut out = [0.0; 3];
                for m in one.iter().filter(|_| by != 0) {
                    let Some(turned) = &legs[m.leg as usize] else { continue };
                    out = add(out, self.met(m, turned, p.rest, add(x, out), if out == [0.0; 3] { by >> (2 * m.leg) } else { u32::MAX }));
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

    fn undone(&self, legs: &[Option<Turned>; LEGS]) -> Undone {
        let mut out = [[[0.0; 4]; 4]; 3];
        for i in 0..4 {
            let Some(back) = legs[i / 2].as_ref().map(|t| t.backs[i % 2]) else { continue };
            let at = self.legs[i / 2].at[i % 2];
            for (r, row) in out.iter_mut().enumerate() {
                (0..3).for_each(|c| row[c][i] = back.m[r][c] as f32);
                row[3][i] = (back.t[r] - at[r]) as f32;
            }
        }
        out.map(|row| row.map(Four::of))
    }

    fn met(&self, m: &Meets, turned: &Turned, rest: Vec3, x: Vec3, by: u32) -> Vec3 {
        let (leg, limbs) = (&self.legs[m.leg as usize], &self.limbs[m.leg as usize]);
        let mut out = [0.0; 3];
        for (k, side) in m.near.iter().enumerate() {
            let Some(side) = side.as_ref().filter(|_| by >> k & 1 != 0 || out != [0.0; 3]) else { continue };
            let by = pushed(&limbs[k], k, side, rest, turned.backs[k].apply(add(x, out)));
            if by != [0.0; 3] {
                out = add(out, mat_vec(&turned.skins[k].m, by));
            }
        }
        let Some((upper, lower, high, share)) = m.knee.filter(|_| by >> 4 & 0b11 != 0 || out != [0.0; 3]) else { return out };
        let off = sub(turned.backs[0].apply(add(x, out)), leg.at[1]);
        let way = add(upper, mat_vec(&turned.lower, lower));
        let (up, long) = (dot(off, way), dot(way, way));
        if up >= 0.0 && up * up >= high * high * long || long < 1e-12 {
            return out;
        }
        let long = long.sqrt();
        let (way, up) = (scale(way, 1.0 / long), up / long);
        let aside = norm(sub(off, scale(way, up))) / leg.radii[2];
        let by = scale(way, (high - up) * share * eased(long) * eased(BESIDE.1 + WIDER - aside));
        add(out, mat_vec(&turned.skins[0].m, by))
    }
}

pub(super) const LEGS: usize = 2;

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
