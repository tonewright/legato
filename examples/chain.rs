// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! A single hanging segment, with the vertical axis supplied by the caller.
use legato::cloth::{Cloth, Hung, Limits, Swing, gravity};
use legato::linear::Affine;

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
    let pose = [Affine::IDENTITY];
    for frame in 0..=60 {
        let time = f64::from(frame) / 60.0;
        cloth.advance(&pose, None, &mut state, time);
        let mut output = pose;
        cloth.read(&mut output, &state, false);
        println!("{time:.3} {:?}", output[0].apply(tip));
    }
}
