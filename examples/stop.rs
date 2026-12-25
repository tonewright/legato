// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! One animated transform stops after moving down at one metre per second.
use legato::Timestamp;
use legato::linear::{Affine, norm, sub};
use legato::slot::Held;
use legato::soft::{Bone, Soft, Spring};

fn main() {
    let tip = [0.0, -0.08, 0.0];
    let spring = Spring {
        directional: true,
        swing: 0.26,
        settle: 0.30,
        limit: 10_f64.to_radians(),
        stretch: 0.0,
    };
    let bone = Bone {
        slot: 0,
        after: None,
        joint: [0.0; 3],
        tip,
        spring: Some(spring),
        adds: None,
    };
    let set = Soft::new(&[bone], 0.1, 1.0).expect("valid spring");
    let mut state = set.state();
    println!("time_us,tip_offset_mm");
    for frame in 0..=60_u32 {
        let time = (frame * 1_000_000 + 30) / 60;
        let z = (0.25 - f64::from(time) * 1e-6).max(0.0);
        let input = [Affine { t: [0.0, 0.0, z], ..Affine::IDENTITY }];
        let now = Timestamp::from_micros(u64::from(time));
        set.step_at(&input, Held::Every, [0.0; 3], &mut state, now);
        let mut output = input;
        set.pose(&mut output, Held::Every, &state, false);
        let delta = sub(output[0].apply(tip), input[0].apply(tip));
        println!("{time},{:.4}", norm(delta) * 1000.0);
    }
}
