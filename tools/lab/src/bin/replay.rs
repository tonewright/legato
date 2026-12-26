// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Compare two independent springs on a single animated skin transform.
use legato::{
    Frame, Limits, Pose, Slot, Timestamp,
    math::{Affine, Vec3, sub},
    presets::Preset,
    soft::{Bone, Config, Soft, SpringResponse},
};
use std::io::{self, BufRead, Write};

const INPUT: &str = "time_us,m00,m01,m02,m03,m10,m11,m12,m13,m20,m21,m22,m23";
const OUTPUT: &str = "time_us,step,off_x_m,off_y_m,off_z_m,classic_dx_mm,classic_dy_mm,classic_dz_mm,directional_dx_mm,directional_dy_mm,directional_dz_mm";
const USAGE: &str = "usage: replay <firm|soft|elastic|heavy> jx jy jz tx ty tz < poses.csv > response.csv";

fn sample(line: &str) -> Result<(Timestamp, Affine), &'static str> {
    let mut fields = line.split(',');
    let us = fields.next().unwrap().parse().map_err(|_| "expected integer microseconds")?;
    let mut values = [0_f32; 12];
    for x in &mut values {
        *x = fields.next().ok_or("short matrix")?.parse().map_err(|_| "invalid matrix value")?;
        if !x.is_finite() {
            return Err("non-finite matrix");
        }
    }
    if fields.next().is_some() {
        return Err("extra field");
    }
    let skin = values.affine();
    if skin.inverse().is_none() {
        return Err("singular matrix");
    }
    Ok((Timestamp::from_micros(us), skin))
}

fn replay(input: impl BufRead, mut out: impl Write, preset: Preset, joint: Vec3, tip: Vec3) -> Result<(), String> {
    let mut lines = input.lines();
    if lines.next().transpose().map_err(|e| e.to_string())?.as_deref() != Some(INPUT) {
        return Err(format!("expected header {INPUT}"));
    }
    let spring = |response| {
        let bone = Bone { slot: 0, after: None, joint, tip, spring: Some(preset.spring(response)), adds: None };
        let set = Soft::new(Config { bones: &[bone], limits: Limits { gap: 0.1, jump: 1.0 } })
            .map_err(|e| format!("invalid rig: {e:?}"))?;
        let state = set.create_state();
        Ok::<_, String>((set, state))
    };
    let mut springs = [spring(SpringResponse::Classic)?, spring(SpringResponse::Directional)?];
    writeln!(out, "{OUTPUT}").map_err(|e| e.to_string())?;
    let mut last = None;
    for (index, line) in lines.enumerate() {
        let number = index + 2;
        let (now, skin) = sample(&line.map_err(|e| e.to_string())?).map_err(|e| format!("line {number}: {e}"))?;
        if last.is_some_and(|t| t >= now) {
            return Err(format!("line {number}: time must increase"));
        }
        last = Some(now);
        let animated = skin.apply(tip);
        let mut row = now.as_micros().to_string();
        for (i, (set, state)) in springs.iter_mut().enumerate() {
            let mut palette = [skin];
            let step = set.step(state, Pose::new(&palette), now).map_err(|e| format!("line {number}: {e:?}"))?;
            if i == 0 {
                let [x, y, z] = animated;
                row.push_str(&format!(",{step:?},{x},{y},{z}"));
            }
            set.evaluate(state, &mut palette, Frame::Current).map_err(|e| format!("line {number}: {e:?}"))?;
            let [x, y, z] = sub(palette[0].apply(tip), animated).map(|d| d * 1000.);
            row.push_str(&format!(",{x},{y},{z}"));
        }
        writeln!(out, "{row}").map_err(|e| e.to_string())?;
    }
    if last.is_none() {
        return Err("no samples".into());
    }
    out.flush().map_err(|e| e.to_string())
}

fn main() -> Result<(), String> {
    let mut args = std::env::args().skip(1);
    let preset = match args.next().as_deref() {
        Some("firm") => Preset::Firm,
        Some("soft") => Preset::Soft,
        Some("elastic") => Preset::Elastic,
        Some("heavy") => Preset::Heavy,
        _ => return Err(USAGE.into()),
    };
    let mut points = [[0_f64; 3]; 2];
    for x in points.iter_mut().flatten() {
        *x = args.next().ok_or(USAGE)?.parse().map_err(|_| USAGE)?;
        if !x.is_finite() {
            return Err(USAGE.into());
        }
    }
    if args.next().is_some() {
        return Err(USAGE.into());
    }
    replay(io::stdin().lock(), io::stdout().lock(), preset, points[0], points[1])
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(samples: &[(u64, f32)]) -> Result<String, String> {
        let mut data = format!("{INPUT}\n");
        for (t, x) in samples {
            data.push_str(&format!("{t},1,0,0,{x},0,1,0,0,0,0,1,0\n"));
        }
        let mut out = Vec::new();
        replay(data.as_bytes(), &mut out, Preset::Soft, [0.; 3], [0., 0.1, 0.])?;
        Ok(String::from_utf8(out).unwrap())
    }

    #[test]
    fn compares_the_same_input_and_reports_resets() {
        let clip = [(0, 0.), (16667, 0.), (33333, 0.05), (50000, 0.05), (200001, 0.), (210001, 2.)];
        let result = run(&clip).unwrap();
        let rows: Vec<_> = result.lines().skip(1).map(|s| s.split(',').collect::<Vec<_>>()).collect();
        assert_eq!(
            rows.iter().map(|r| r[1]).collect::<Vec<_>>(),
            ["New", "Advanced", "Advanced", "Advanced", "Gap", "Jump"]
        );
        for i in [0, 1, 4, 5] {
            assert!(rows[i][5..].iter().all(|v| v.parse::<f64>().unwrap().abs() < 1e-8));
        }
        assert!((rows[2][2].parse::<f64>().unwrap() - 0.05).abs() < 1e-7);
        let x = |i: usize| rows[2][i].parse::<f64>().unwrap();
        assert!(x(5).abs() > 0.1 && x(8).abs() > 0.1);
        assert!((x(5) - x(8)).abs() > 1e-6);
    }

    #[test]
    fn rejects_bad_tracks() {
        for t in [10, 9] {
            assert!(run(&[(10, 0.), (t, 0.)]).is_err());
        }
        assert!(run(&[]).is_err());
        assert!(run(&[(0, f32::NAN)]).is_err());
        assert!(sample("1,1,2").is_err());
        assert!(sample("1,0,0,0,0,0,0,0,0,0,0,0,0").is_err());
        assert!(sample("1,1,0,0,0,0,1,0,0,0,0,1,0,0").is_err());
    }
}
