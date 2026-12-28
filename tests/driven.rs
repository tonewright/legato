// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Analytic checks for the driven CPU and its packed representation.
use legato::{
    Frame, FrameError, Limits, Pose, Step, Timestamp,
    gpu::driven as gpu,
    math::{Affine, IDENTITY3, Mat3},
    presets::Preset,
    soft::{self, Bone, SpringResponse, driven::*},
};
const LANES: usize = legato::gpu::soft::MOST_BONES as usize;
const I: Affine = Affine::IDENTITY;
const LIMITS: Limits = Limits { gap: 0.1, jump: 1. };
const BONE: Bone = Bone { slot: 2, joint: [1., 0., 0.], tip: [1., 0.1, 0.], spring: None, after: None, adds: None };
const DRIVER: Direction = Direction {
    reference: 0,
    first: Axis { slot: 1, bind: [0., 1., 0.] },
    second: None,
    lag_seconds: None,
    activation: None,
};
const MATRIX: Mat3 = [[0.02, 0., 0.], [0.; 3], [0.; 3]];
const SLIDE: Map<'static> = Map { pose: &[MATRIX], lag: &[], limit: [0.01, 0., 0.] };
const TARGET: Target<'static> = Target { bone: 0, driver: Driver::Direction(0), translation: Some(SLIDE), scale: None };
const GATE: Activation = Activation { low: 0.1, high: 1., seconds: 0.001 };
fn mixed(
    bones: &[Bone],
    directions: &[Direction],
    bends: &[Bend],
    targets: &[Target<'_>],
) -> Result<Driven, ConfigError> {
    Driven::new(Config { bones, limits: LIMITS, directions, bends, targets })
}
fn build(bones: &[Bone], directions: &[Direction], targets: &[Target<'_>]) -> Result<Driven, ConfigError> {
    mixed(bones, directions, &[], targets)
}
fn rig(driver: Direction, target: Target<'_>) -> Driven {
    build(&[BONE], &[driver], &[target]).unwrap()
}
fn at(t: u64) -> Timestamp {
    Timestamp::from_micros(t)
}
fn axis(x: f64) -> Affine {
    let y = (1. - x * x).sqrt();
    Affine { m: [[y, x, 0.], [-x, y, 0.], [0., 0., 1.]], ..I }
}
fn close(x: f64, y: f64) {
    // Allow roundoff from f64 rotations in analytic checks.
    assert!((x - y).abs() < 1e-10, "{x} vs {y}");
}
fn read(d: &Driven, s: &State, frame: Frame) -> f64 {
    let mut output = [I; 3];
    d.evaluate(s, &mut output, frame).unwrap();
    output[2].t[0]
}

#[test]
fn cloned_definitions_share_identity_and_instance_histories_diverge() {
    fn shared<T: Send + Sync>() {}
    shared::<Driven>();
    shared::<State>();
    shared::<gpu::Prepared>();

    let def = rig(DRIVER, TARGET);
    let cloned = def.clone();
    let mut original = def.create_state();
    let pose = [I, axis(0.25), I];
    cloned.step(&mut original, Pose::new(&pose), at(0)).unwrap();
    let mut copy = original.clone();
    def.step(&mut copy, Pose::new(&[I; 3]), at(10000)).unwrap();
    close(read(&cloned, &original, Frame::Current), 0.005);
    close(read(&cloned, &copy, Frame::Current), 0.);
    close(read(&cloned, &copy, Frame::Previous), 0.005);
}

#[test]
fn slide_masks_history_and_late_completion() {
    let rig = rig(DRIVER, TARGET);
    let mut s = rig.create_state();
    let mut input = [I, axis(0.25), I];
    assert_eq!(rig.input_slots().collect::<Vec<_>>(), [2, 0, 1]);
    assert_eq!(rig.output_slots().collect::<Vec<_>>(), [2]);
    assert_eq!(rig.required_slots(), Some(3));
    assert_eq!(rig.step(&mut s, Pose::new(&input), at(0)), Ok(Step::New));
    close(read(&rig, &s, Frame::Current), 0.005);
    close(read(&rig, &s, Frame::Previous), 0.);
    input[1] = axis(0.8);
    assert_eq!(rig.step(&mut s, Pose::new(&input).with_mask(&[0b101]), at(10000)), Ok(Step::Advanced));
    close(read(&rig, &s, Frame::Current), 0.);
    close(read(&rig, &s, Frame::Previous), 0.005);
    assert_eq!(rig.step(&mut s, Pose::new(&input), at(10000)), Ok(Step::Filled));
    input[1] = I;
    for t in [9999, 10000] {
        assert_eq!(rig.step(&mut s, Pose::new(&input), at(t)), Ok(Step::Unchanged));
        close(read(&rig, &s, Frame::Current), 0.01);
        close(read(&rig, &s, Frame::Previous), 0.005);
    }
    input[1] = axis(-0.25);
    assert_eq!(rig.step(&mut s, Pose::new(&input), at(150000)), Ok(Step::Gap));
    close(read(&rig, &s, Frame::Previous), 0.);
    close(read(&rig, &s, Frame::Current), -0.005);
    input[0].m[0][0] = 0.;
    rig.step(&mut s, Pose::new(&input), at(160000)).unwrap();
    close(read(&rig, &s, Frame::Current), 0.);
}

#[test]
fn scale_about_pivot_parent_inheritance_and_additive_output() {
    let basis = [[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]];
    let gain = Scale { basis, map: Map { pose: &[[[1., 0., 0.], [0.; 3], [0.; 3]]], lag: &[], limit: [0.25; 3] } };
    let targets = [Target { scale: Some(gain), ..TARGET }, Target { bone: 2, scale: Some(gain), ..TARGET }];
    let bones = [BONE, Bone { slot: 3, after: Some(0), ..BONE }, Bone { slot: 5, adds: Some(4), ..BONE }];
    let d = build(&bones, &[DRIVER], &targets).unwrap().with_influence(&[0.5, 0., 0.5]).unwrap();
    let mut state = d.create_state();
    let p = Affine { m: [[0., -2., 0.], [-1., 0., 0.], [0., 0., 3.]], t: [1., 2., 3.] };
    let mut rows = [I, axis(0.8), p, p, I, p];
    d.step(&mut state, Pose::new(&rows), at(1)).unwrap();
    d.evaluate(&state, &mut rows, Frame::Current).unwrap();
    assert_eq!(rows[2], rows[3]);
    assert_eq!(rows[5], p);
    close(rows[2].apply(BONE.joint)[1], 0.995);
    close(rows[2].m[0][1], -2.25);
    close(rows[4].m[0][1], -0.25);
    close(rows[4].t[1], -0.005);
    let mut collapsed = [I, axis(0.8), p, p, I, p];
    collapsed[2].m[2][2] = 0.;
    d.evaluate(&state, &mut collapsed, Frame::Current).unwrap();
    close(collapsed[2].m[0][1], -2.);
    close(collapsed[2].t[1], 1.995);
}

#[test]
fn lag_uses_elapsed_time_and_gate_reseeds() {
    let lag = Map { pose: &[], lag: &[MATRIX], limit: [1.; 3] };
    let d = rig(Direction { lag_seconds: Some(0.1), ..DRIVER }, Target { translation: Some(lag), ..TARGET });
    for hz in [30u64, 60, 120, 144] {
        let mut state = d.create_state();
        d.step(&mut state, Pose::new(&[I; 3]), at(0)).unwrap();
        for k in 1..=hz / 2 {
            d.step(&mut state, Pose::new(&[I, axis(0.5), I]), at(k * 1_000_000 / hz)).unwrap();
        }
        close(read(&d, &state, Frame::Current), 0.01 * (-5.0f64).exp());
    }
    let d = rig(Direction { activation: Some(GATE), ..DRIVER }, TARGET);
    let mut state = d.create_state();
    for (t, x, extra, result, expect) in [
        (0, 0.5, 0., Step::New, 0.),
        (10000, -0.5, 0., Step::Advanced, -0.01),
        (20000, -0.5, 0., Step::Advanced, 0.),
        (30000, 0.5, 2., Step::Jump, 0.),
    ] {
        let input = [I, axis(x), I];
        assert_eq!(d.step(&mut state, Pose::new(&input).with_travel([extra, 0., 0.]), at(t)), Ok(result));
        close(read(&d, &state, Frame::Current), expect);
    }
}

#[test]
fn validation_is_atomic_and_gpu_limits_are_separate() {
    let d = rig(DRIVER, TARGET);
    let mut state = d.create_state();
    let input = [I, axis(0.25)];
    assert_eq!(d.step(&mut state, Pose::new(&input[..1]).with_rows(&[I]), at(1)), Err(FrameError::MissingSlot(1)));
    assert_eq!(d.step(&mut state, Pose::new(&input).with_rows(&[I]), at(1)), Ok(Step::New));
    let other = d.clone().with_influence(&[0.]).unwrap();
    let mut output = [I; 3];
    assert_eq!(other.evaluate(&state, &mut output, Frame::Current), Err(FrameError::WrongDefinition));
    assert_eq!(output, [I; 3]);
    let p = d.prepare_gpu().unwrap();
    assert!(!p.bend_only());
    assert!(gpu::holds(p.words(), 3));
    assert!(!gpu::holds(p.words(), 2));
    assert!(!legato::gpu::soft::holds(p.words(), 3));
    for n in 0..p.words().len() {
        assert!(!gpu::holds(&p.words()[..n], 3))
    }
    // Corrupt each header word, the translation offset and the last coefficient.
    let [_, _, _, targets, ..] = p.words() else { unreachable!() };
    for i in (0..gpu::DRIVEN_HEADER as usize).chain([*targets as usize + 1, p.words().len() - 1]) {
        let mut bad = p.words().to_vec();
        bad[i] = u32::MAX;
        assert!(!gpu::holds(&bad, 3));
    }
    // Two driver slots plus one bone beyond the GPU group limit.
    const SLOTS: usize = 2 + LANES + 1;
    let many: Vec<_> = (2..SLOTS).map(|slot| Bone { slot, ..BONE }).collect();
    let large = build(&many, &[DRIVER], &[TARGET]).unwrap();
    assert_eq!(large.prepare_gpu(), Err(legato::gpu::GpuError::Bones));
    let mut rows = [I; SLOTS];
    rows[1] = axis(0.8);
    let mut s = large.create_state();
    large.step(&mut s, Pose::new(&rows), at(10)).unwrap();
    large.evaluate_with_workspace(&s, &mut rows, Frame::Current, &mut large.create_workspace()).unwrap();
    close(rows[2].t[0], 0.01);
}

#[test]
fn invalid_inputs_and_lost_gpu_precision_are_rejected() {
    let rejected = |d: Direction, t: Target<'_>| build(&[BONE], &[d], &[t]).is_err();
    assert!(rejected(Direction { lag_seconds: Some(f64::NAN), ..DRIVER }, TARGET));
    assert!(rejected(Direction { activation: Some(Activation { high: GATE.low, ..GATE }), ..DRIVER }, TARGET));
    assert!(rejected(DRIVER, Target { translation: None, ..TARGET }));
    assert!(rejected(DRIVER, Target { scale: Some(Scale { basis: [[0.; 3]; 3], map: SLIDE }), ..TARGET }));
    assert!(rejected(DRIVER, Target { translation: Some(Map { lag: &[MATRIX], ..SLIDE }), ..TARGET }));
    assert!(build(&[BONE], &[DRIVER], &[TARGET, TARGET]).is_err());
    let d = rig(
        DRIVER,
        Target { scale: Some(Scale { basis: IDENTITY3, map: Map { limit: [1. - 1e-10; 3], ..SLIDE } }), ..TARGET },
    );
    assert_eq!(d.prepare_gpu(), Err(legato::gpu::GpuError::Number));
    let spring = Bone { spring: Some(Preset::Soft.spring(SpringResponse::Classic)), ..BONE };
    let gate = Direction { activation: Some(Activation { low: 1., high: 1. + 1e-10, ..GATE }), ..DRIVER };
    let d = build(&[spring], &[gate], &[Target { translation: None, ..TARGET }]).unwrap();
    assert_eq!(d.prepare_gpu(), Err(legato::gpu::GpuError::Number));
}
#[test]
fn shared_maps_respect_each_target_weight_and_common_motion() {
    let targets = [TARGET, Target { bone: 1, ..TARGET }];
    let bones = [BONE, Bone { slot: 3, ..BONE }];
    let rig = build(&bones, &[DRIVER], &targets).unwrap().with_influence(&[1., 0.25]).unwrap();
    let mut state = rig.create_state();
    let r = Affine { m: [[0., -2., 0.], [-1., 0., 0.], [0., 0., 3.]], t: [40., -5., 0.] };
    let mut input = [r, r, I, I];
    let first = at(10);
    rig.step(&mut state, Pose::new(&input), first).unwrap();
    let mut output = input;
    rig.evaluate(&state, &mut output, Frame::Current).unwrap();
    assert_eq!(output, input);
    let [a, b, _] = axis(0.25).m;
    input[1].m = [[-2. * b[0], -2. * b[1], 0.], [-a[0], -a[1], 0.], [0., 0., 3.]];
    rig.step(&mut state, Pose::new(&input), at(20000)).unwrap();
    for _ in 0..3 {
        let mut output = input;
        rig.evaluate(&state, &mut output, Frame::Current).unwrap();
        close(output[2].t[0], 0.005);
        close(output[3].t[0], 0.00125);
    }
}

#[test]
fn shared_rotated_scale_preserves_each_pivot_and_principal_axis() {
    use legato_math::{add, scale, transpose};

    // Every off-diagonal entry matters, including XZ and YZ.
    let basis = [[0.6, -0.48, 0.64], [0.8, 0.36, -0.48], [0., 0.8, 0.6]];
    let gains = [0.4, -0.2, 0.1];
    let map = Map { pose: &[Bend::coefficients(gains)], lag: &[], limit: [0.5; 3] };
    let target = Target { translation: None, scale: Some(Scale { basis, map }), ..TARGET };
    let bones = [BONE, Bone { slot: 3, joint: [0., 0.2, -0.1], ..BONE }];
    let targets = [target, Target { bone: 1, ..target }];
    let weights = [0.25, 1.];
    let rig = build(&bones, &[DRIVER], &targets).unwrap().with_influence(&weights).unwrap();
    let mut state = rig.create_state();
    let reflected = Affine { m: [[-1.2, 0.1, 0.], [0., 0.9, 0.2], [0., 0., 1.]], t: [0., 0.2, 0.] };
    for (time, x) in [(0, 0.5), (10000, -0.25)] {
        let input = [I, axis(x), reflected, axis(0.3)];
        rig.step(&mut state, Pose::new(&input), at(time)).unwrap();
    }
    for (frame, x) in [(Frame::Previous, 0.5), (Frame::Current, -0.25)] {
        let input = [I, axis(x), reflected, axis(0.3)];
        let mut rows = input;
        rig.evaluate(&state, &mut rows, frame).unwrap();
        for (bone, weight) in bones.iter().zip(weights) {
            let j = bone.joint;
            for (a, b) in rows[bone.slot].apply(j).into_iter().zip(input[bone.slot].apply(j)) {
                close(a, b);
            }
            for (direction, gain) in transpose(&basis).into_iter().zip(gains) {
                let actual = rows[bone.slot].apply(add(j, direction));
                let expected = input[bone.slot].apply(add(j, scale(direction, 1. + f64::from(weight) * x * gain)));
                for (a, b) in actual.into_iter().zip(expected) {
                    close(a, b);
                }
            }
        }
    }
}

#[test]
fn rotated_scale_on_translated_rows_respects_the_normalized_singularity_cutoff() {
    // Stretch along the first basis axis. The other two axes must stay fixed.
    let basis = [[0.6, -0.8, 0.], [0.8, 0.6, 0.], [0., 0., 1.]];
    let gains = [Bend::coefficients([0.4, 0., 0.])];
    let map = Map { pose: &gains, lag: &[], limit: [0.5; 3] };
    let target = Target { scale: Some(Scale { basis, map }), ..TARGET };
    for spring in [None, Some(Preset::Soft.spring(SpringResponse::Directional))] {
        let bones = [Bone { spring, adds: Some(3), ..BONE }];
        let d = build(&bones, &[DRIVER], &[target]).unwrap();
        let mut state = d.create_state();
        let skin = Affine { t: [2., -1., 3.], ..I };
        let input = [I, axis(0.25), skin, I];
        d.step(&mut state, Pose::new(&input), at(0)).unwrap();
        // Evaluate the cached row and changed rows on both sides of the cutoff.
        for (z, stretch) in [(1., 0.1), (1e-6, 0.), (2e-6, 0.1), (1., 0.1)] {
            let mut rows = input;
            rows[2].m[2][2] = z;
            d.evaluate(&state, &mut rows, Frame::Current).unwrap();
            let delta = rows[3];
            let pivot = delta.apply(BONE.joint);
            close(pivot[0], 0.005);
            close(pivot[1], 0.);
            close(pivot[2], 0.);
            for i in 0..3 {
                for j in 0..3 {
                    close(delta.m[i][j], stretch * basis[i][0] * basis[j][0]);
                }
            }
        }
    }
}

#[test]
fn pose_and_lag_only_channels_keep_distinct_terms() {
    let pose = Map { pose: &[MATRIX], lag: &[], limit: [0.1; 3] };
    let lag = Map { pose: &[], lag: &[MATRIX], ..pose };
    let target = Target { translation: Some(pose), scale: Some(Scale { map: lag, basis: IDENTITY3 }), ..TARGET };
    let driver = Direction { lag_seconds: Some(0.1), ..DRIVER };
    let d = rig(driver, target);
    let mut state = d.create_state();
    let mut input = [I, axis(0.5), I];
    d.step(&mut state, Pose::new(&input), at(0)).unwrap();
    d.step(&mut state, Pose::new(&[I; 3]), at(10000)).unwrap();
    d.evaluate(&state, &mut input, Frame::Previous).unwrap();
    close(input[2].m[0][0], 1.);
    close(input[2].t[0], 0.01);
    let mut rows = [I; 3];
    d.evaluate(&state, &mut rows, Frame::Current).unwrap();
    let lag = -0.01 * (-0.1_f64).exp();
    close(rows[2].m[0][0], 1. + lag);
    close(rows[2].t[0], -lag);
    assert_eq!(d.prepare_gpu().unwrap().kernel(), gpu::Kernel::Springless);
}

#[test]
fn spring_history_uses_the_requested_pose_and_inherits_the_live_parent() {
    // Only the child has a driven spring. The compact input and the palette differ.
    let spring = Some(Preset::Soft.spring(SpringResponse::Directional));
    let bones = [Bone { slot: 2, spring, ..BONE }, Bone { slot: 3, after: Some(0), spring, adds: Some(4), ..BONE }];
    let scale = Scale { basis: IDENTITY3, map: SLIDE };
    let d = build(&bones, &[DRIVER], &[Target { bone: 1, scale: Some(scale), ..TARGET }]).unwrap();
    let mut state = d.create_state();
    let mut rows = [I, axis(0.35), I, I, I];
    let child = axis(0.4);
    let compact = [I, child];
    let sample = Pose::new(&rows).with_rows(&compact);
    d.step(&mut state, sample, at(0)).unwrap();
    d.step(&mut state, sample, at(10_000)).unwrap();

    let read = |state: &State, parent, child, frame| {
        let mut output = [I, I, parent, child, I];
        d.evaluate(state, &mut output, frame).unwrap();
        output[4]
    };
    let expected = read(&state, I, child, Frame::Current);
    assert_ne!(expected, read(&state, I, I, Frame::Current));
    rows[1] = axis(-0.2);
    rows[2].t[0] = 0.02; // Accelerate the parent so its pivot affects the child.
    assert_eq!(d.step(&mut state, Pose::new(&rows), at(27_000)), Ok(Step::Advanced));
    assert_eq!(read(&state, I, child, Frame::Previous), expected);
    let alternate = read(&state, I, I, Frame::Previous);
    close(alternate.m[0][0], 0.007);
    close(alternate.t[0], 0.);
    assert_eq!(read(&state, I, child, Frame::Previous), expected);
    let original = read(&state, I, I, Frame::Current);
    assert_ne!(read(&state, axis(0.7), I, Frame::Current), original);
    assert_eq!(d.step(&mut state, Pose::new(&rows), at(250_000)), Ok(Step::Gap));
    assert_eq!(read(&state, I, I, Frame::Previous), Affine { m: [[0.; 3]; 3], t: [0.; 3] });
}

#[test]
fn late_driver_replaces_the_spring_correction_even_if_the_target_is_now_masked() {
    let bone = Bone { spring: Some(Preset::Soft.spring(SpringResponse::Classic)), ..BONE };
    let d = build(&[bone], &[DRIVER], &[TARGET]).unwrap();
    let mut state = d.create_state();
    let rows = [I, axis(0.25), I];
    let input = Pose::new(&rows);
    d.step(&mut state, input.with_mask(&[0b101]), at(0)).unwrap();
    close(read(&d, &state, Frame::Current), 0.);
    assert_eq!(d.step(&mut state, input.with_mask(&[0b011]), at(0)), Ok(Step::Filled));
    close(read(&d, &state, Frame::Current), 0.005);
    d.step(&mut state, input, at(10_000)).unwrap();
    close(read(&d, &state, Frame::Previous), 0.005);
}

#[test]
fn disabling_a_target_preserves_the_original_slot_and_rejects_old_history() {
    // Re-encoding a host row would lose the marker even for an identity transform.
    #[derive(Clone, Copy)]
    struct Marked(Affine, bool);
    impl legato::Slot for Marked {
        fn affine(&self) -> Affine {
            self.0
        }
        fn of(value: Affine) -> Self {
            Self(value, false)
        }
    }

    let bone = Bone { spring: Some(Preset::Soft.spring(SpringResponse::Classic)), ..BONE };
    let active = build(&[bone], &[DRIVER], &[TARGET]).unwrap();
    let mut old = active.create_state();
    let input = [I, axis(0.25), I];
    active.step(&mut old, Pose::new(&input), at(0)).unwrap();
    let disabled = active.with_influence(&[0.]).unwrap();
    let mut out = input.map(|row| Marked(row, true));
    assert_eq!(disabled.evaluate(&old, &mut out, Frame::Current), Err(FrameError::WrongDefinition));
    let mut state = disabled.create_state();
    disabled.step(&mut state, Pose::new(&input), at(0)).unwrap();
    disabled.evaluate(&state, &mut out, Frame::Current).unwrap();
    assert!(out[2].1);
    assert_eq!(out[2].0, I);

    // An untargeted child of a disabled target only inherits, so its slot stays untouched too.
    let tree = [bone, Bone { slot: 3, after: Some(0), spring: None, ..bone }];
    let rig = build(&tree, &[DRIVER], &[TARGET]).unwrap().with_influence(&[0., 1.]).unwrap();
    let mut state = rig.create_state();
    let input = [I, axis(0.25), I, axis(0.4)];
    rig.step(&mut state, Pose::new(&input), at(0)).unwrap();
    let mut out = input.map(|row| Marked(row, true));
    rig.evaluate(&state, &mut out, Frame::Current).unwrap();
    assert!(out.iter().all(|row| row.1));
}

#[test]
fn spring_caches_match_sparse_evaluation_on_changed_poses_and_resets() {
    // An extra untargeted bone forces local evaluation of the same springs.
    for (count, tree) in [(2, true), (2, false), (LANES, true), (LANES + 1, false), (LANES + 1, true)] {
        let bones: Vec<_> = (0..=count)
            .map(|k| {
                let mut spring = Preset::Soft.spring(SpringResponse::Directional);
                if k % 3 == 2 {
                    spring.settle *= 1.5;
                }
                Bone {
                    slot: k + 2,
                    spring: Some(spring),
                    after: if tree { k.checked_sub(1) } else { None },
                    adds: (k == count - 1).then_some(count + 3),
                    ..BONE
                }
            })
            .collect();
        let basis = axis(0.6).m;
        let targets: Vec<_> = (0..count)
            .rev()
            .map(|bone| Target { bone, scale: Some(Scale { basis, map: Map { limit: [0.2; 3], ..SLIDE } }), ..TARGET })
            .collect();
        let make = |bones: &[Bone]| build(bones, &[DRIVER], &targets).unwrap();
        let fast = make(&bones[..count]);
        let local = make(&bones);
        let (mut x, mut y) = (fast.create_state(), local.create_state());
        let mut previous = vec![I; count + 4];
        let mut input = previous.clone();
        let all = u64::MAX;
        for (t, angle, mask) in [
            (0, 0.2, all),
            (10_000, 0.3, all),
            (22_000, 0.4, all),
            (31_000, 0.5, all & !(1 << 2)),
            (31_000, 0.5, all),
            (42_000, 0.25, all),
            (200_000, 0., all),
        ] {
            input[1] = axis(angle);
            input[2].t[0] = angle * 0.1;
            let availability = [mask];
            let pose = Pose::new(&input).with_mask(&availability);
            assert_eq!(fast.step(&mut x, pose, at(t)).unwrap(), local.step(&mut y, pose, at(t)).unwrap());
            for (frame, rows) in [(Frame::Current, &input), (Frame::Previous, &previous)] {
                for changed in [false, true, false] {
                    let mut a = rows.clone();
                    if changed {
                        a[2] = axis(-0.4);
                    }
                    let mut b = a.clone();
                    fast.evaluate(&x, &mut a, frame).unwrap();
                    local.evaluate(&y, &mut b, frame).unwrap();
                    for slot in fast.output_slots() {
                        assert_eq!(a[slot], b[slot], "{count} bones, tree={tree} at {t}, {frame:?}, slot {slot}");
                    }
                }
            }
            previous.clone_from(&input);
        }
        let mut short = input[..count + 3].to_vec();
        let original = short.clone();
        assert_eq!(fast.evaluate(&x, &mut short, Frame::Current), Err(FrameError::MissingSlot(count + 3)));
        assert_eq!(short, original);
    }
}

#[test]
fn neutral_correction_preserves_both_spring_responses() {
    for response in [SpringResponse::Classic, SpringResponse::Directional] {
        let mut spring = Preset::Soft.spring(response);
        spring.stretch = 0.1;
        let bones = [Bone { spring: Some(spring), ..BONE }];
        let base = soft::Soft::new(soft::Config { bones: &bones, limits: LIMITS }).unwrap();
        let driven = build(&bones, &[DRIVER], &[TARGET]).unwrap();
        let mut a = base.create_state();
        let mut b = driven.create_state();
        for i in 0..120 {
            let now = at(i * 16_667); // Rounded 60 Hz.
            let mut rows = [I; 3];
            rows[2].t = [0.1 * (i as f64 * 0.18).sin(), 0.05 * (i as f64 * 0.2).cos(), 0.];
            base.step(&mut a, Pose::new(&rows), now).unwrap();
            driven.step(&mut b, Pose::new(&rows), now).unwrap();
            let mut test = rows;
            base.evaluate(&a, &mut rows, Frame::Current).unwrap();
            driven.evaluate(&b, &mut test, Frame::Current).unwrap();
            for (v, w) in rows[2].m.iter().flatten().chain(&rows[2].t).zip(test[2].m.iter().flatten().chain(&test[2].t))
            {
                close(*v, *w);
            }
        }
    }
}

#[test]
fn gpu_specialization_requires_every_parent_and_channel_to_qualify() {
    use gpu::Kernel::*;
    let active = Bone { spring: Some(Preset::Soft.spring(SpringResponse::Classic)), ..BONE };
    let independent = [active, Bone { slot: 3, ..BONE }];
    let mut hierarchy = independent;
    hierarchy[1].after = Some(0);
    let scale = Scale { basis: [[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]], map: SLIDE };
    let matched = Target { scale: Some(scale), ..TARGET };
    let second = Target { bone: 1, ..matched };
    let kernel = |bones: &[Bone], targets: &[Target<'_>]| {
        let rig = build(bones, &[DRIVER], targets).unwrap();
        rig.prepare_gpu().unwrap().kernel()
    };
    assert_eq!(kernel(&hierarchy, &[matched, second]), General);
    assert_eq!(kernel(&hierarchy, &[matched]), General);
    assert_eq!(kernel(&independent, &[matched]), Matched);
    assert_eq!(kernel(&independent, &[second, matched]), Matched);
    assert_eq!(kernel(&independent, &[second, TARGET]), Independent);
    let different_limits = Map { limit: [0.02; 3], ..SLIDE };
    let different_pose = Map { pose: &[IDENTITY3], ..SLIDE };
    for translation in [None, Some(different_limits), Some(different_pose)] {
        assert_eq!(kernel(&independent, &[matched, Target { translation, ..second }]), Independent);
    }
    let driver = Direction { lag_seconds: Some(0.06), ..DRIVER };
    let lag_only = Map { pose: &[], lag: &[MATRIX], ..SLIDE };
    let target = Target { translation: Some(lag_only), ..matched };
    assert_eq!(rig(driver, target).prepare_gpu().unwrap().kernel(), Springless);
    assert_eq!(kernel(&[BONE], &[matched]), Springless);
    assert_eq!(kernel(&[BONE, Bone { after: Some(0), slot: 3, ..BONE }], &[matched]), General);
    let single = build(&[active], &[driver], &[target]).unwrap();
    assert_eq!(single.prepare_gpu().unwrap().kernel(), Independent);
    let gated = Bone { spring: Some(Preset::Soft.spring(SpringResponse::Classic)), ..BONE };
    let gate = Direction { activation: Some(GATE), ..DRIVER };
    let gate_only = Target { translation: None, ..TARGET };
    let prepared = build(&[gated], &[gate], &[gate_only]).unwrap().prepare_gpu().unwrap();
    assert_eq!(prepared.kernel(), Independent);
}

#[test]
fn packed_channels_share_only_compatible_offsets() {
    let bones = [BONE, Bone { slot: 3, ..BONE }, Bone { slot: 4, ..BONE }, Bone { slot: 5, ..BONE }];
    let scale = Scale { basis: IDENTITY3, map: SLIDE };
    let other = Scale { basis: [[0., 1., 0.], [1., 0., 0.], [0., 0., -1.]], ..scale };
    let a = Target { scale: Some(scale), ..TARGET };
    let b = Target { bone: 1, scale: Some(other), ..a };
    let c = Target { bone: 2, translation: Some(Map { limit: [0.02; 3], ..SLIDE }), ..b };
    let d = Target { bone: 3, driver: Driver::Direction(1), ..c };
    let drivers = [DRIVER, Direction { lag_seconds: Some(0.06), ..DRIVER }];
    let pack = |targets: &[Target<'_>]| build(&bones, &drivers, targets).unwrap().prepare_gpu().unwrap();
    let p = pack(&[d, c, b, a]); // Pack by bone even if bindings arrive out of order.
    let [_, _, driver_start, targets, ..] = p.words() else { unreachable!() };
    let at = |i: usize| *targets as usize + i * gpu::TARGET_WORDS as usize;
    let offsets = |i| [p.words()[at(i) + 1], p.words()[at(i) + 2]];
    let [ta, sa] = offsets(0);
    let [tb, sb] = offsets(1);
    let [tc, sc] = offsets(2);
    let [td, sd] = offsets(3);
    assert_eq!(ta, tb);
    assert_ne!(sa, sb); // Same gains but a different basis.
    assert_ne!(tb, tc);
    assert_eq!(sb, sc);
    assert_ne!(tc, td); // Driver lag support changed.
    assert_ne!(sc, sd);
    assert!(gpu::holds(p.words(), 6));
    for (field, offset) in [(at(2) + 1, sb), (at(1) + 2, ta), (at(3) + 1, tc), (at(3) + 2, sc)] {
        let mut bad = p.words().to_vec();
        bad[field] = offset;
        assert!(!gpu::holds(&bad, 6));
    }
    // Remove the duplicated tail so only the incompatible lag signature rules out reuse.
    let mut alias = p.words()[..td as usize].to_vec();
    alias[at(3) + 1] = tc;
    alias[at(3) + 2] = sc;
    assert!(!gpu::holds(&alias, 6));
    let driver_start = *driver_start as usize;
    alias[driver_start + (gpu::DRIVER_WORDS + gpu::DRIVER_LAG) as usize] = 0;
    assert!(gpu::holds(&alias, 6));

    let mut extra = p.words().to_vec();
    extra.push(0);
    assert!(!gpu::holds(&extra, 6));
}

#[test]
fn separated_targets_share_only_compatible_channels_in_bone_order() {
    let bones = [2, 3, 4, 5].map(|slot| Bone { slot, ..BONE });
    let a = Target { scale: Some(Scale { basis: IDENTITY3, map: SLIDE }), ..TARGET };
    let other = Map { limit: [0.002; 3], ..SLIDE };
    let b = Target { bone: 1, translation: Some(other), scale: Some(Scale { basis: IDENTITY3, map: other }), ..a };
    let c = Target { bone: 2, ..a };
    let d = Target { bone: 3, ..b };
    let build = |targets: &[Target<'_>]| build(&bones, &[DRIVER], targets).unwrap();
    let rig = build(&[a, b, c, d]);
    let packed = rig.prepare_gpu().unwrap();
    assert_eq!(packed, build(&[d, b, a, c]).prepare_gpu().unwrap());
    let words = packed.words();
    let start = words[3] as usize;
    let stride = gpu::TARGET_WORDS as usize;
    assert_eq!(&words[start..start + 2 * stride], &words[start + 2 * stride..start + 4 * stride]);
    assert!(gpu::holds(words, 6));
    for len in 0..words.len() {
        assert!(!gpu::holds(&words[..len], 6));
    }
    for bad in [words[start + 1] + 1, words[start + 2], u32::MAX - 1] {
        let mut wrong = words.to_vec();
        wrong[start + 2 * stride + 1] = bad;
        assert!(!gpu::holds(&wrong, 6));
    }

    let mut state = rig.create_state();
    let mut input = [I, axis(0.5), I, I, I, I];
    rig.step(&mut state, Pose::new(&input), at(0)).unwrap();
    rig.evaluate(&state, &mut input, Frame::Current).unwrap();
    for (row, gain) in input[2..].iter().zip([0.01, 0.002, 0.01, 0.002]) {
        close(row.m[0][0], 1. + gain);
    }
}

#[test]
fn duplicate_without_targets_preserves_saved_additive_rows() {
    let bone = Bone { adds: Some(3), ..BONE };
    let rig = build(&[bone], &[DRIVER], &[TARGET]).unwrap();
    let mut state = rig.create_state();
    let input = [I, axis(0.5), I, I];
    rig.step(&mut state, Pose::new(&input), at(1)).unwrap();
    assert_eq!(rig.step(&mut state, Pose::new(&input).with_mask(&[0b11]), at(1)), Ok(Step::Unchanged));
    rig.step(&mut state, Pose::new(&[I; 4]), at(16001)).unwrap();
    let mut rows = input;
    rig.evaluate(&state, &mut rows, Frame::Previous).unwrap();
    close(rows[3].t[0], 0.01);
}

#[test]
fn every_gpu_lane_can_own_a_driver() {
    const SLOTS: u32 = LANES as u32 + 2; // Reference and source precede the bones.
    let bones: Vec<_> = (0..LANES).map(|i| Bone { slot: i + 2, ..BONE }).collect();
    let targets: Vec<_> = (0..LANES).map(|i| Target { bone: i, driver: Driver::Direction(i), ..TARGET }).collect();
    let d = build(&bones, &[DRIVER; LANES], &targets).unwrap();
    let p = d.prepare_gpu().unwrap();
    assert_eq!(gpu::DRIVEN_MAGIC, u32::from_be_bytes(*b"LGD4"));
    assert_eq!(p.threads(), 2 * legato::gpu::soft::MOST_BONES);
    assert_eq!(gpu::SAVED_WORDS, 1 + 3 * 12);
    assert_eq!(gpu::DRIVER_STATE, 3 + 4 * 3 + 1);
    assert_eq!(gpu::DRIVEN_SPRING_STATE, 4 * 3 + 2);
    assert_eq!(p.state_words(), LANES as u32 * (gpu::DRIVEN_SPRING_STATE + gpu::DRIVER_STATE + gpu::SAVED_WORDS));
    assert!(gpu::holds(p.words(), SLOTS));
    let mut bad = p.words().to_vec();
    bad[0] = u32::from_be_bytes(*b"LGD1");
    assert!(!gpu::holds(&bad, SLOTS));
    bad.copy_from_slice(p.words());
    let [_, _, drivers, targets, ..] = p.words() else { unreachable!() };
    let start = *targets as usize;
    let last = LANES - 1;
    assert_eq!(bad[start + 1], bad[start + last * gpu::TARGET_WORDS as usize + 1]);
    let second = *drivers as usize + gpu::DRIVER_WORDS as usize;
    let extra_axis = second + gpu::DRIVER_SECOND as usize;
    bad[extra_axis] = 1;
    bad[extra_axis + 2] = 1.0f32.to_bits();
    assert!(!gpu::holds(&bad, SLOTS));
    bad.copy_from_slice(p.words());
    bad[start] = last as u32; // Driver zero now has no target.
    assert!(!gpu::holds(&bad, SLOTS));
}

#[test]
fn batched_drivers_match_independent_instances_with_late_inputs() {
    // The first two share a batch. Different sources or filters must split it.
    let d = Direction { lag_seconds: Some(0.06), activation: Some(Activation { seconds: 0.1, ..GATE }), ..DRIVER };
    let drivers = [
        d,
        Direction { first: Axis { bind: [1., 0., 0.], ..d.first }, ..d },
        Direction { reference: 6, ..d },
        Direction { reference: 6, first: Axis { slot: 7, ..d.first }, ..d },
        Direction { lag_seconds: Some(0.02), activation: None, ..d },
    ];
    let map = Map { pose: &[MATRIX], lag: &[MATRIX], limit: [0.1; 3] };
    let target = Target { translation: Some(map), scale: Some(Scale { basis: IDENTITY3, map }), ..TARGET };
    let bones = [2, 3, 4, 5, 8].map(|slot| Bone { slot, ..BONE });
    let targets = std::array::from_fn::<_, 5, _>(|i| Target { bone: i, driver: Driver::Direction(i), ..target });
    let group = build(&bones, &drivers, &targets).unwrap();
    let mut state = group.create_state();
    let mut separate = drivers.map(|driver| {
        let single = rig(driver, target);
        let state = single.create_state();
        (single, state)
    });
    let mut previous = [I; 9];
    let mut last_time = None;
    let mut current = previous;
    let all = (1_u64 << current.len()) - 1;
    let missing_source = all & !(1 << 7);
    let missing_reference = all & !(1 << 6);
    for (time, x, mask) in [
        (1, 0., all),
        (11000, 0.2, all),
        (21000, -0.5, missing_source),
        (21000, -0.5, all),
        (36000, 0.6, missing_reference),
        (36000, 0.6, all),
        (51000, 0.7, all),
        (180000, -0.3, all),
        (200000, 0.1, all),
    ] {
        if last_time != Some(time) {
            previous = current;
            last_time = Some(time);
        }
        current[1] = axis(x);
        if time == 36000 && mask == missing_reference {
            // Collapse only the X bind direction, then fill it at the same timestamp.
            current[1].m[0][0] = 0.;
            current[1].m[1][0] = 0.;
        }
        current[6] = axis(-0.2 * x);
        current[7] = axis(0.5 * x);
        let masks = [mask];
        let pose = Pose::new(&current).with_mask(&masks);
        group.step(&mut state, pose, at(time)).unwrap();
        for (def, s) in &mut separate {
            def.step(s, pose, at(time)).unwrap();
        }
        for (frame, rows) in [(Frame::Previous, previous), (Frame::Current, current)] {
            let mut out = rows;
            group.evaluate(&state, &mut out, frame).unwrap();
            for (i, (def, s)) in separate.iter().enumerate() {
                let mut expected = rows;
                def.evaluate(s, &mut expected, frame).unwrap();
                assert_eq!(out[bones[i].slot], expected[2], "driver {i} at {time} {frame:?}");
            }
        }
    }
}

const HINGE: Bend = Bend {
    points: [
        Point { slot: 0, bind: [-1., 0., 0.] },
        Point { slot: 1, bind: [0.; 3] },
        Point { slot: 3, bind: [1., 0., 0.] },
    ],
    onset_radians: std::f64::consts::FRAC_PI_2,
};

#[test]
fn bend_is_unsigned_and_uses_animated_points_in_scene_space() {
    let growth = [Bend::coefficients([0., -0.2, 0.1])];
    let scale = Scale { basis: IDENTITY3, map: Map { pose: &growth, lag: &[], limit: [0.5; 3] } };
    let d = mixed(&[BONE], &[], &[HINGE], &[Target { scale: Some(scale), driver: Driver::Bend(0), ..TARGET }])
        .unwrap()
        .with_influence(&[0.5])
        .unwrap();
    assert!(d.prepare_gpu().unwrap().bend_only());
    assert_eq!(d.input_slots().collect::<Vec<_>>(), [2, 0, 1, 3]);
    assert_eq!(d.required_slots(), Some(4));
    let mut s = d.create_state();
    for (i, degrees) in [0., 45., 90., 120., -120., 180.].into_iter().enumerate() {
        let angle = f64::to_radians(degrees);
        let (sin, cos) = angle.sin_cos();
        // Common quarter turn, uniform scale and large translation. Only the end translates locally.
        let mut rows = [Affine { m: [[0., -2., 0.], [2., 0., 0.], [0., 0., 2.]], t: [1e4, -2e4, 0.] }; 4];
        rows[2] = I;
        rows[3].t[0] -= 2. * sin;
        rows[3].t[1] += 2. * (cos - 1.);
        d.step(&mut s, Pose::new(&rows), at(i as u64 * 10000)).unwrap();
        d.evaluate(&s, &mut rows, Frame::Current).unwrap();
        let k = (-cos).max(0.);
        close(rows[2].t[0], 0.5 * (0.02 * k).min(0.01));
        close(rows[2].m[1][1], 1. - 0.1 * k);
        close(rows[2].m[2][2], 1. + 0.05 * k);
    }
}

#[test]
fn bend_dropouts_fill_once_and_reset_previous() {
    let d = mixed(&[BONE], &[], &[HINGE], &[Target { driver: Driver::Bend(0), ..TARGET }]).unwrap();
    let mut s = d.create_state();
    let mut rows = [I; 4];
    rows[3].t[0] = -2.;
    assert_eq!(d.step(&mut s, Pose::new(&rows[..3]), at(0)), Err(FrameError::MissingSlot(3)));
    assert_eq!(d.step(&mut s, Pose::new(&rows), at(0)), Ok(Step::New));
    close(read(&d, &s, Frame::Current), 0.01);
    let mut collapsed = rows;
    collapsed[3].t[0] = -1.;
    for (i, pose) in [Pose::new(&collapsed), Pose::new(&rows).with_mask(&[0b1101])].into_iter().enumerate() {
        let now = at((i as u64 + 1) * 10000);
        assert_eq!(d.step(&mut s, pose, now), Ok(Step::Advanced));
        close(read(&d, &s, Frame::Previous), 0.01);
        close(read(&d, &s, Frame::Current), 0.);
        assert_eq!(d.step(&mut s, Pose::new(&rows), now), Ok(Step::Filled));
        assert_eq!(d.step(&mut s, Pose::new(&[I; 4]), now), Ok(Step::Unchanged));
        close(read(&d, &s, Frame::Current), 0.01);
    }
    assert_eq!(d.step(&mut s, Pose::new(&rows), at(200000)), Ok(Step::Gap));
    close(read(&d, &s, Frame::Previous), 0.);
    close(read(&d, &s, Frame::Current), 0.01);
}

#[test]
fn mixed_bends_validate_slots_terms_and_packed_records() {
    let bones = [BONE, Bone { slot: 4, adds: Some(5), ..BONE }];
    let build = |bend, target| mixed(&bones, &[DRIVER], &[bend], &[TARGET, target]);
    let target = Target { bone: 1, driver: Driver::Bend(0), ..TARGET };
    // Each driver kind has its own indices, both in targets and in errors.
    for driver in [Driver::Direction(1), Driver::Bend(1), Driver::Bend(usize::MAX)] {
        assert_eq!(build(HINGE, Target { driver, ..target }).unwrap_err(), ConfigError::Target(1));
    }
    assert_eq!(build(HINGE, Target { bone: 1, ..TARGET }).unwrap_err(), ConfigError::Bend(0));
    let bend_only = [Target { bone: 0, ..target }];
    assert_eq!(mixed(&bones, &[DRIVER], &[HINGE], &bend_only).unwrap_err(), ConfigError::Direction(0));
    assert_eq!(mixed(&bones, &[], &[], &bend_only).unwrap_err(), ConfigError::Empty);
    for angle in [-0.1, std::f64::consts::PI, f64::NAN, f64::INFINITY] {
        assert_eq!(build(Bend { onset_radians: angle, ..HINGE }, target).unwrap_err(), ConfigError::Bend(0));
    }
    let mut bad = HINGE;
    bad.points[1].bind[0] = f64::NAN;
    assert_eq!(build(bad, target).unwrap_err(), ConfigError::Bend(0));
    bad.points[1] = Point { slot: 5, bind: [0.; 3] };
    assert_eq!(build(bad, target).unwrap_err(), ConfigError::Bend(0));
    let lag = Map { lag: &[MATRIX], ..SLIDE };
    assert_eq!(build(HINGE, Target { translation: Some(lag), ..target }).unwrap_err(), ConfigError::Target(1));
    let p = build(HINGE, target).unwrap().prepare_gpu().unwrap();
    assert!(!p.bend_only());
    let w = p.words();
    assert!(gpu::holds(w, 6));
    let start = w[gpu::DRIVER_AT as usize] + gpu::DRIVER_WORDS;
    let map = w[(w[gpu::TARGET_AT as usize] + gpu::TARGET_WORDS + 1) as usize];
    for (at, value) in [
        (gpu::BEND_START, 3),
        (start, 5),
        (start + gpu::DRIVER_SECOND, 6),
        (start + gpu::BEND_JOINT, f32::NAN.to_bits()),
        (start + gpu::BEND_CUTOFF, 2_f32.to_bits()),
        (map + gpu::MAP_HEADER - 1, gpu::LAG_TERM),
    ] {
        let mut altered = w.to_vec();
        altered[at as usize] = value;
        assert!(!gpu::holds(&altered, 6));
    }
}

#[test]
fn springless_rows_match_parent_composition_across_resets_and_dropouts() {
    // An inert parent forces the full composition path without changing the motion.
    let parent = Bone { slot: 6, ..BONE };
    let bones = [BONE, Bone { slot: 3, adds: Some(4), ..BONE }, Bone { slot: 5, ..BONE }];
    let child = |b| Bone { after: Some(0), ..b };
    let tree = [parent, child(bones[0]), child(bones[1]), child(bones[2])];
    let map = Map { pose: &[IDENTITY3], lag: &[MATRIX], limit: [0.3; 3] };
    let driver = Direction { lag_seconds: Some(0.06), ..DRIVER };
    let scale = Scale { basis: [[0.6, -0.8, 0.], [0.8, 0.6, 0.], [0., 0., 1.]], map };
    let targets = [
        Target { scale: Some(scale), ..TARGET },
        Target { bone: 1, scale: Some(Scale { basis: IDENTITY3, map }), ..TARGET },
    ];
    let fast = build(&bones, &[driver], &targets).unwrap().with_influence(&[0.6, 1., 1.]).unwrap();
    let reference = build(&tree, &[driver], &targets.map(|t| Target { bone: t.bone + 1, ..t }))
        .unwrap()
        .with_influence(&[0., 0.6, 1., 1.])
        .unwrap();
    let (mut a, mut b) = (fast.create_state(), reference.create_state());
    let mut previous = [I; 7];
    let mut current = previous;
    let mut last = None;
    let all = (1u64 << current.len()) - 1;
    let mut scratch = fast.create_workspace();
    for (time, x, mask, shift, expected) in [
        (1, 0.3, all, 0., Step::New),
        (10001, -0.2, all & !(1 << 3), 0., Step::Advanced),
        (10001, -0.2, all, 0., Step::Filled),
        (20001, 0.1, all & !(1 << 1), 0., Step::Advanced),
        (20001, 0.1, all, 0., Step::Filled),
        // Last bone alone jumps. Previously visited rows also lose history.
        (30001, 0.4, all, 2., Step::Jump),
        (40001, 0.2, all, 2., Step::Advanced),
        (45001, 0.5, all, 2., Step::Advanced),
        (200001, 0.3, all, 2., Step::Gap),
    ] {
        if last != Some(time) {
            previous = current;
            last = Some(time);
        }
        current[1] = axis(x);
        current[2] = Affine { m: [[-1.2, 0.1, 0.], [0., 0.9, 0.2], [0., 0., 1.]], t: [0.1, -0.3, 0.] };
        // Collapse the transverse axis without moving the tip across the jump threshold.
        current[3].m[2][2] = if time == 40001 { 0. } else { 1. };
        current[5].t[1] = shift;
        let masks = [mask];
        let compact = [current[2], current[3], current[5]];
        let pose = Pose::new(&current).with_mask(&masks);
        assert_eq!(fast.step(&mut a, pose.with_rows(&compact), at(time)), Ok(expected));
        assert_eq!(reference.step(&mut b, pose, at(time)), Ok(expected));
        for (frame, rows) in [(Frame::Previous, previous), (Frame::Current, current)] {
            let (mut actual, mut control) = (rows, rows);
            fast.evaluate_with_workspace(&a, &mut actual, frame, &mut scratch).unwrap();
            reference.evaluate(&b, &mut control, frame).unwrap();
            for (p, q) in actual.iter().zip(control) {
                for (u, v) in p.m.iter().flatten().chain(&p.t).zip(q.m.iter().flatten().chain(&q.t)) {
                    close(*u, *v);
                }
            }
        }
    }
    let mut short = [I; 4];
    assert!(matches!(fast.evaluate(&a, &mut short, Frame::Current), Err(FrameError::MissingSlot(_))));
    assert_eq!(short, [I; 4]);
}

#[test]
fn springless_read_checks_output_slots_and_clears_neutral_deltas() {
    // The highest driver slot is needed only during sampling. The additive
    // destination is needed only when writing, even for an inactive binding.
    let bone = Bone { adds: Some(4), ..BONE };
    let driver = Direction { reference: 7, ..DRIVER };
    let d = build(&[bone], &[driver], &[TARGET]).unwrap();
    let mut state = d.create_state();
    let mut input = [I; 8];
    input[1] = axis(0.25);
    d.step(&mut state, Pose::new(&input), at(1)).unwrap();
    input[1] = I;
    d.step(&mut state, Pose::new(&input), at(10001)).unwrap();
    let mut out = [I; 5];
    assert_eq!(d.evaluate(&state, &mut out[..4], Frame::Current), Err(FrameError::MissingSlot(4)));
    assert_eq!(out, [I; 5]);
    d.evaluate(&state, &mut out, Frame::Previous).unwrap();
    close(out[4].t[0], 0.005);
    d.evaluate(&state, &mut out, Frame::Current).unwrap();
    assert_eq!(out[4], Affine { m: [[0.; 3]; 3], t: [0.; 3] });
    assert_eq!(&out[..4], &[I; 4]);
}
