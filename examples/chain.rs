// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Move the attachment 80 mm sideways over 0.25 s, then measure the tip's follow-through.
use legato::Timestamp;
use legato::cloth::{Cloth, Hung, Limits, Swing, gravity};
use legato::linear::{Affine, norm, sub};

fn main() {
    let tip = [0.1, 0.0, -0.1];
    let chain = [Hung {
        slot: 0,
        after: None,
        joint: [0.0; 3],
        swing: Swing {
            stiff: 2.0,
            damp: 0.55,
            cone: 0.8,
            tip: Some(tip),
            ring: None,
        },
    }];
    let cloth = Cloth::new(&chain, vec![], gravity([0.0, 0.0, 1.0], 1.0),
                           Limits { gap: 0.1, jump: 1.0 }).expect("valid chain");
    let mut state = cloth.state();
    println!("time_s,attachment_x_mm,tip_offset_mm");
    for frame in 0..=60 {
        let time = f64::from(frame) / 60.0;
        let x = 0.08 * (time / 0.25).min(1.0);
        let pose = [Affine { t: [x, 0.0, 0.0], ..Affine::IDENTITY }];
        let now = Timestamp::from_seconds(time).expect("finite frame time");
        cloth.advance_at(&pose, None, &mut state, now);
        let mut output = pose;
        cloth.read(&mut output, &state, false);
        let offset = sub(output[0].apply(tip), pose[0].apply(tip));
        println!("{time:.3},{:.2},{:.4}", x * 1000.0, norm(offset) * 1000.0);
    }
}
