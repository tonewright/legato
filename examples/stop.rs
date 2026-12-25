// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! One animated transform stops after moving down at one metre per second.
use legato::math::{Affine, norm, sub};
use legato::soft::{Bone, Soft, SpringResponse};
use legato::{Frame, Limits, Pose, Timestamp};
use legato::{diagnostics::Probe, presets::Preset};

fn main() {
    let tip = [0.0, -0.08, 0.0];
    let mut spring = Preset::Soft.spring(SpringResponse::Directional);
    spring.limit = 10_f64.to_radians();
    let mut probe = Probe::new(0.0005).unwrap();
    let bone = Bone { slot: 0, after: None, joint: [0.0; 3], tip, spring: Some(spring), adds: None };
    let set = Soft::new(legato::soft::Config { bones: &[bone], limits: Limits { gap: 0.1, jump: 1.0 } })
        .expect("valid spring");
    let mut state = set.create_state();
    println!("time_us,tip_offset_mm");
    for frame in 0..=60_u32 {
        let time = (frame * 1_000_000 + 30) / 60;
        let z = (0.25 - f64::from(time) * 1e-6).max(0.0);
        let input = [Affine { t: [0.0, 0.0, z], ..Affine::IDENTITY }];
        let now = Timestamp::from_micros(u64::from(time));
        set.step(&mut state, Pose::new(&input), now).unwrap();
        let mut output = input;
        set.evaluate(&state, &mut output, Frame::Current).unwrap();
        probe.observe(now, input[0].apply(tip), output[0].apply(tip));
        let delta = sub(output[0].apply(tip), input[0].apply(tip));
        println!("{time},{:.4}", norm(delta) * 1000.0);
    }
    if let Some((at, distance)) = probe.peak() {
        eprintln!("Peak {:.3} mm at {} us", distance * 1000.0, at.as_micros());
    }
    if let Some(at) = probe.last_above() {
        eprintln!("Last sample above 0.5 mm at {} us", at.as_micros());
    }
}
