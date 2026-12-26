// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Compare spring and chain motion on identical, already composed skin palettes.
use legato::{
    Frame, Limits, Pose, Slot, Timestamp, cloth,
    collision::Capsule,
    math::{Affine, Vec3, norm, sub},
    presets::Preset,
    soft,
};
use std::io::{self, BufRead, Write};

const RIG: &str = "kind,group,parent,jx,jy,jz,tx,ty,tz,radius";
const INPUT: &str = "time_us,reset,slot,m00,m01,m02,m03,m10,m11,m12,m13,m20,m21,m22,m23";
const LIMITS: Limits = Limits { gap: 0.1, jump: 1.0 };

struct Link {
    group: u32,
    joint: Vec3,
    tip: Vec3,
    parent: Option<usize>,
    radius: f64,
    kind: String,
}

fn number(s: &str) -> Result<f64, String> {
    s.parse::<f64>().ok().filter(|v| v.is_finite()).ok_or_else(|| format!("invalid number {s}"))
}

fn rig(data: &str) -> Result<Vec<Link>, String> {
    let mut lines = data.lines();
    if lines.next() != Some(RIG) {
        return Err(format!("expected {RIG}"));
    }
    let mut links: Vec<Link> = Vec::new();
    for line in lines {
        let fields: Vec<_> = line.split(',').collect();
        let [kind, group, parent, x, y, z, a, b, c, r] = fields[..] else { return Err("invalid link".into()) };
        let group = group.parse().map_err(|_| "invalid group")?;
        let joint = [number(x)?, number(y)?, number(z)?];
        let tip = [number(a)?, number(b)?, number(c)?];
        let radius = number(r)?;
        if !matches!(kind, "spring" | "cloth" | "capsule")
            || if kind == "capsule" { radius <= 0. } else { radius != 0. }
        {
            return Err("invalid link kind or radius".into());
        }
        let parent = if parent == "-" {
            None
        } else {
            let at: usize = parent.parse().map_err(|_| "invalid parent")?;
            let p = links.get(at).ok_or("parent must precede child")?;
            if kind == "capsule" || p.kind != kind || p.group != group || (kind == "cloth" && p.tip != joint) {
                return Err("incompatible attachment".into());
            }
            Some(at)
        };
        links.push(Link { kind: kind.into(), group, joint, tip, parent, radius });
    }
    if links.iter().all(|l| l.kind == "capsule") {
        return Err("no moving links".into());
    }
    Ok(links)
}

fn replay(links: &[Link], weight: f32, input: impl BufRead, mut out: impl Write) -> Result<(), String> {
    let mut springs = Vec::new();
    let mut chains = Vec::new();
    let mut local = vec![0; links.len()];
    let groups: std::collections::BTreeSet<_> = links.iter().map(|l| l.group).collect();
    for group in groups {
        let mut bones = Vec::new();
        let mut hung: Vec<cloth::Hung> = Vec::new();
        let mut capsules = Vec::new();
        for (slot, l) in links.iter().enumerate().filter(|(_, l)| l.group == group) {
            let after = l.parent.map(|p| local[p]);
            let (joint, tip) = (l.joint, l.tip);
            match l.kind.as_str() {
                "spring" => {
                    local[slot] = bones.len();
                    bones.push(soft::Bone { slot, after, joint, tip, spring: None, adds: None });
                }
                "cloth" => {
                    local[slot] = hung.len();
                    if let Some(p) = after {
                        hung[p].swing.tip = None;
                    }
                    let swing = cloth::Swing { stiff: 2., damp: 0.4, cone: 0.6, tip: Some(tip), ring: None };
                    hung.push(cloth::Hung { slot, after, joint, swing });
                }
                _ => capsules.push(Capsule { slot, from: joint, to: tip, radius: l.radius }),
            }
        }
        if !bones.is_empty() {
            for response in [soft::SpringResponse::Classic, soft::SpringResponse::Directional] {
                for b in &mut bones {
                    b.spring = Some(Preset::Soft.spring(response));
                }
                let set =
                    soft::Soft::new(soft::Config { bones: &bones, limits: LIMITS }).map_err(|e| format!("{e:?}"))?;
                let set = set.with_influence(&vec![weight; bones.len()]).ok_or("invalid influence")?;
                let state = set.create_state();
                let workspace = set.create_workspace();
                let mode = if response == soft::SpringResponse::Classic { "classic" } else { "directional" };
                springs.push((set, state, workspace, mode));
            }
        }
        if !hung.is_empty() {
            let set = cloth::Cloth::new(cloth::Config {
                bones: &hung,
                capsules,
                gravity: [0., 0., -9.81].into(),
                limits: LIMITS,
            })
            .map_err(|e| format!("{e:?}"))?;
            let set = set.with_influence(&vec![weight; hung.len()]).ok_or("invalid influence")?;
            let state = set.create_state();
            chains.push((set, state));
        } else if !capsules.is_empty() {
            return Err("capsule without a cloth group".into());
        }
    }
    let mut lines = input.lines();
    let io = |e: io::Error| e.to_string();
    if lines.next().transpose().map_err(io)?.as_deref() != Some(INPUT) {
        return Err(format!("expected {INPUT}"));
    }
    writeln!(out, "time_us,slot,group,mode,step,off_x,off_y,off_z,x,y,z,offset_mm").map_err(io)?;
    let mut palette = vec![Affine::IDENTITY; links.len()];
    let mut image = palette.clone();
    let mut last = None;
    let mut frame = None;
    let mut next = 0;
    for (i, line) in lines.enumerate() {
        let line = line.map_err(io)?;
        let f: Vec<_> = line.split(',').collect();
        let bad = || format!("bad frame or row order on line {}", i + 2);
        if f.len() != 15 || f[2].parse() != Ok(next) || !matches!(f[1], "0" | "1") {
            return Err(bad());
        }
        let us = f[0].parse::<u64>().map_err(|_| bad())?;
        let reset = f[1] == "1";
        if last.is_some_and(|t| t >= us) || frame.is_some_and(|v| v != (us, reset)) {
            return Err(bad());
        }
        frame = Some((us, reset));
        let mut row = [0f32; 12];
        for (x, value) in row.iter_mut().zip(&f[3..]) {
            *x = number(value)? as f32;
            if !x.is_finite() {
                return Err(bad());
            }
        }
        palette[next] = row.affine();
        if palette[next].inverse().is_none() {
            return Err(bad());
        }
        next += 1;
        if next != links.len() {
            continue;
        }
        let now = Timestamp::from_micros(us);
        let mut emit = |slot: usize, mode: &str, step: legato::Step, skin: Affine| {
            let link = &links[slot];
            let off = palette[slot].apply(link.tip);
            let final_tip = skin.apply(link.tip);
            let [a, b, c] = off;
            let [x, y, z] = final_tip;
            let mm = 1000. * norm(sub(final_tip, off));
            writeln!(out, "{us},{slot},{},{mode},{step:?},{a},{b},{c},{x},{y},{z},{mm}", link.group).map_err(io)
        };
        for (set, state, workspace, mode) in &mut springs {
            if reset {
                *state = set.create_state();
            }
            let step = set.step(state, Pose::new(&palette), now).map_err(|e| format!("{e:?}"))?;
            image.copy_from_slice(&palette);
            set.evaluate_with_workspace(state, &mut image, Frame::Current, workspace).map_err(|e| format!("{e:?}"))?;
            for slot in set.output_slots() {
                emit(slot, mode, step, image[slot])?;
            }
        }
        for (set, state) in &mut chains {
            if reset {
                *state = set.create_state();
            }
            let step = set.step(state, Pose::new(&palette), now).map_err(|e| format!("{e:?}"))?;
            image.copy_from_slice(&palette);
            set.evaluate(state, &mut image, Frame::Current).map_err(|e| format!("{e:?}"))?;
            for slot in set.output_slots() {
                emit(slot, "cloth", step, image[slot])?;
            }
        }
        last = Some(us);
        frame = None;
        next = 0;
    }
    if last.is_none() || next != 0 {
        return Err("empty or incomplete frame".into());
    }
    out.flush().map_err(io)
}

fn main() -> Result<(), String> {
    let path = std::env::args().nth(1).ok_or("usage: hierarchy rig.csv < poses.csv > motion.csv")?;
    let links = rig(&std::fs::read_to_string(path).map_err(|e| e.to_string())?)?;
    let weight = std::env::args().nth(2).unwrap_or_else(|| "1".into()).parse().map_err(|_| "invalid influence")?;
    replay(&links, weight, io::stdin().lock(), io::BufWriter::new(io::stdout().lock()))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn one_group_can_jump_without_resetting_another() {
        let links = rig(&format!("{RIG}\nspring,0,-,0,0,0,0,0,-.08,0\nspring,1,-,0,0,0,0,0,-.08,0")).unwrap();
        let mut csv = format!("{INPUT}\n");
        for (t, x) in [(0, 0.), (16667, 2.)] {
            for (slot, move_by) in [x, 0.].iter().enumerate() {
                csv.push_str(&format!("{t},0,{slot},1,0,0,{move_by},0,1,0,0,0,0,1,0\n"));
            }
        }
        let mut out = Vec::new();
        replay(&links, 1., csv.as_bytes(), &mut out).unwrap();
        let output = String::from_utf8(out).unwrap();
        assert!(output.contains("16667,0,0,classic,Jump"));
        assert!(output.contains("16667,1,1,directional,Advanced"));
        csv.push_str("33334,1,0,1,0,0,0,0,1,0,0,0,0,1,0\n");
        assert!(replay(&links, 1., csv.as_bytes(), io::sink()).is_err());
    }
}
