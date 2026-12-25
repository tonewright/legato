// SPDX-FileCopyrightText: 2026 stringwright
// SPDX-License-Identifier: GPL-3.0-or-later

//! Public contract for consumers of the 0.2 API.
use legato::math::Affine;
use legato::presets::Preset;
use legato::soft::SpringResponse;
use legato::{Frame, FrameError, Limits, Pose, Step, Timestamp, cloth, diagnostics, gpu, soft};

const LIMITS: Limits = Limits { gap: 0.1, jump: 1.0 };
const REST: [Affine; 2] = [Affine::IDENTITY; 2];

fn bone(slot: usize) -> soft::Bone {
    soft::Bone {
        slot,
        after: None,
        joint: [0.0; 3],
        tip: [0.0, -0.08, 0.0],
        spring: Some(Preset::Soft.spring(SpringResponse::Directional)),
        adds: None,
    }
}

fn springs() -> soft::Soft {
    let bones = [soft::Bone { adds: Some(1), ..bone(0) }];
    soft::Soft::new(soft::Config { bones: &bones, limits: LIMITS }).unwrap()
}

fn chain() -> cloth::Cloth {
    let bones = [cloth::Hung {
        slot: 1,
        after: None,
        joint: [0.0; 3],
        swing: cloth::Swing { stiff: 2.0, damp: 0.5, cone: 0.8, tip: Some(bone(0).tip), ring: None },
    }];
    cloth::Cloth::new(cloth::Config {
        bones: &bones,
        capsules: vec![],
        gravity: cloth::Gravity::earth([0.0, 1.0, 0.0], 1.0).unwrap(),
        limits: LIMITS,
    })
    .unwrap()
}

#[test]
fn definitions_share_read_access_and_clones_accept_the_same_history() {
    fn shared<T: Send + Sync>() {}
    shared::<soft::Soft>();
    shared::<cloth::Cloth>();
    shared::<soft::State>();
    shared::<cloth::State>();
    shared::<gpu::Prepared>();
    macro_rules! check {
        ($make:ident) => {{
            let def = $make();
            let other = $make();
            let mut state = def.create_state();
            let time = Timestamp::default();
            let mut output = REST;
            assert_eq!(other.step(&mut state, Pose::new(&REST), time), Err(FrameError::WrongDefinition));
            assert_eq!(other.evaluate(&state, &mut output, Frame::Current), Err(FrameError::WrongDefinition));
            assert_eq!(output, REST);
            assert_eq!(def.clone().step(&mut state, Pose::new(&REST), time), Ok(Step::New));
            assert_eq!(def.step(&mut state, Pose::new(&REST), time), Ok(Step::Unchanged));
            def.evaluate(&state.clone(), &mut output, Frame::Previous).unwrap();
        }};
    }
    check!(springs);
    check!(chain);
}

#[test]
fn invalid_inputs_leave_history_and_output_untouched() {
    let def = springs();
    let mut state = def.create_state();
    let time = Timestamp::default();
    let pose = Pose::new(&REST);
    assert_eq!(def.step(&mut state, pose.with_rows(&[]), time), Err(FrameError::MissingRows));
    assert_eq!(def.step(&mut state, pose.with_travel([f64::NAN; 3]), time), Err(FrameError::InvalidTravel));
    assert_eq!(def.step(&mut state, pose, time), Ok(Step::New));
    let mut output = REST;
    assert_eq!(def.evaluate(&state, &mut output[..1], Frame::Current), Err(FrameError::MissingSlot(1)));
    assert_eq!(output, REST);

    let def = chain();
    let mut state = def.create_state();
    assert_eq!(def.step(&mut state, pose.with_mask(&[3]), time), Err(FrameError::UnsupportedPose));
    assert_eq!(def.step(&mut state, Pose::new(&REST[..1]), time), Err(FrameError::MissingSlot(1)));
    assert_eq!(def.step(&mut state, Pose::new(&[]).with_rows(&REST[..1]), time), Ok(Step::New));
}

#[test]
fn preparation_describes_one_workgroup_and_its_storage() {
    let long = soft::Soft::new(soft::Config { bones: &[bone(0)], limits: Limits { gap: 5_000.0, ..LIMITS } }).unwrap();
    assert_eq!(long.prepare_gpu(), Err(gpu::GpuError::Gap));
    let wide = soft::Soft::new(soft::Config { bones: &[bone(0)], limits: Limits { jump: 1e50, ..LIMITS } }).unwrap();
    assert_eq!(wide.prepare_gpu(), Err(gpu::GpuError::Number));
    let packed = springs().prepare_gpu().unwrap();
    assert_eq!(packed.kernel(), gpu::Kernel::Soft);
    assert_eq!(packed.threads(), gpu::soft::MOST_BONES);
    assert_eq!(packed.state_words(), gpu::soft::KEPT_WORDS);
    assert_eq!(packed.words().len(), (gpu::soft::SOFT_HEADER + gpu::soft::SOFT_BONE_WORDS) as usize);
    let packed = chain().prepare_gpu().unwrap();
    assert_eq!(packed.kernel(), gpu::Kernel::Cloth);
    assert_eq!(packed.threads(), gpu::cloth::MOST_BONES);
    assert_eq!(packed.state_words(), gpu::cloth::KEPT_HEADER + gpu::cloth::KEPT_BONE_WORDS);
    assert!(gpu::cloth::holds(packed.words(), 2));
}

#[test]
fn presets_and_isolation_are_explicit_inputs() {
    for preset in [Preset::Firm, Preset::Soft, Preset::Elastic, Preset::Heavy] {
        let classic = preset.spring(SpringResponse::Classic);
        let directional = preset.spring(SpringResponse::Directional);
        assert_eq!(classic, soft::Spring { response: SpringResponse::Classic, ..directional });
        let bones = [soft::Bone { spring: Some(directional), ..bone(0) }];
        soft::Soft::new(soft::Config { bones: &bones, limits: LIMITS }).unwrap();
    }
    let mut bones = [bone(0), soft::Bone { after: Some(0), ..bone(1) }];
    assert!(!diagnostics::isolate(&mut bones, 2));
    assert!(bones.iter().all(|b| b.spring.is_some()));
    assert!(diagnostics::isolate(&mut bones, 0));
    assert_eq!(bones[0].spring, Some(diagnostics::exaggerated()));
    assert_eq!((bones[1].spring, bones[1].after), (None, Some(0)));
}

#[test]
fn probe_tracks_peak_and_last_crossing_in_scene_units() {
    assert!(diagnostics::Probe::new(-1.0).is_none());
    let mut probe = diagnostics::Probe::new(1.0).unwrap();
    let t = Timestamp::from_micros;
    for (us, distance, accepted) in
        [(0, 2.0, true), (1, 2.0, true), (1, 9.0, false), (2, f64::NAN, false), (2, 1.0, true)]
    {
        assert_eq!(probe.observe(t(us), [0.0; 3], [distance, 0.0, 0.0]), accepted);
    }
    assert_eq!(probe.samples(), 3);
    assert_eq!(probe.peak(), Some((t(0), 2.0)));
    assert_eq!(probe.last_above(), Some(t(1)));
}

#[test]
fn masking_preserves_the_previous_sample_and_resets_the_returning_spring() {
    let def = springs();
    let mut state = def.create_state();
    let mut animated = REST;
    let t = Timestamp::from_micros;
    for (us, x) in [(0, 0.0), (10_000, 0.01), (20_000, 0.01)] {
        animated[0].t[0] = x;
        def.step(&mut state, Pose::new(&animated), t(us)).unwrap();
    }
    let evaluate = |state: &soft::State, frame| {
        let mut output = animated;
        def.evaluate(state, &mut output, frame).unwrap();
        output[1].rows()
    };
    let active = evaluate(&state, Frame::Current);
    let zero = [[0.0; 4]; 3];
    assert_ne!(active, zero);
    def.step(&mut state, Pose::new(&animated).with_mask(&[]), t(30_000)).unwrap();
    assert_eq!(evaluate(&state, Frame::Previous), active);
    assert_eq!(evaluate(&state, Frame::Current), zero);
    def.step(&mut state, Pose::new(&animated), t(40_000)).unwrap();
    assert_eq!(evaluate(&state, Frame::Previous), zero);
    assert_eq!(evaluate(&state, Frame::Current), zero);
}

#[test]
fn metadata_describes_compact_rows_and_real_destinations() {
    let bones = [soft::Bone { adds: Some(8), ..bone(3) }, soft::Bone { adds: Some(2), ..bone(3) }, bone(4)];
    let def = soft::Soft::new(soft::Config { bones: &bones, limits: LIMITS }).unwrap();
    assert_eq!(def.bone_count(), 3);
    assert_eq!(def.input_slots().collect::<Vec<_>>(), [3, 3, 4]);
    assert_eq!(def.output_slots().collect::<Vec<_>>(), [8, 2, 4]);
    assert_eq!(def.additive_slots().collect::<Vec<_>>(), [8, 2]);
    assert_eq!(def.required_slots(), Some(9));
    let huge = soft::Soft::new(soft::Config { bones: &[bone(usize::MAX)], limits: LIMITS }).unwrap();
    assert_eq!(huge.required_slots(), None);
    let empty = soft::Soft::new(soft::Config { bones: &[], limits: LIMITS }).unwrap();
    assert_eq!(empty.required_slots(), Some(0));
    assert_eq!(chain().bone_count(), 1);
    assert_eq!(chain().output_slots().collect::<Vec<_>>(), [1]);
    assert_eq!(chain().required_slots(), Some(2));
}

#[test]
fn late_rows_fill_once_and_preserve_both_frames_of_the_other_spring() {
    let def = soft::Soft::new(soft::Config { bones: &[bone(0), bone(1)], limits: LIMITS }).unwrap();
    let mut state = def.create_state();
    let t = Timestamp::from_micros;
    let mut input = REST;
    for (us, x) in [(0, 0.0), (10_000, 0.01), (20_000, 0.01)] {
        for row in &mut input {
            row.t[0] = x;
        }
        def.step(&mut state, Pose::new(&input), t(us)).unwrap();
    }
    let evaluate = |s: &soft::State, frame| {
        let mut out = input;
        def.evaluate(s, &mut out, frame).unwrap();
        out
    };
    let before = evaluate(&state, Frame::Current);
    assert_ne!(before[1], input[1]);
    let partial = Pose::new(&input).with_mask(&[1]);
    assert_eq!(def.step(&mut state, partial, t(30_000)), Ok(Step::Advanced));
    let first = evaluate(&state, Frame::Current);
    assert_eq!(def.step(&mut state, partial, t(30_000)), Ok(Step::Unchanged));
    assert_eq!(def.step(&mut state, Pose::new(&input), t(29_999)), Ok(Step::Unchanged));
    assert_eq!(def.step(&mut state, Pose::new(&input), t(30_000)), Ok(Step::Filled));
    assert_eq!(def.step(&mut state, Pose::new(&input), t(30_000)), Ok(Step::Unchanged));
    assert_eq!(evaluate(&state, Frame::Previous), before);
    assert_eq!(evaluate(&state, Frame::Current), first);
    assert_eq!(
        def.step(&mut state, Pose::new(&input).with_active_colliders(&[]), t(40_000)),
        Err(FrameError::UnsupportedPose)
    );
}

#[test]
fn packed_springs_reject_invalid_geometry_parameters_and_ownership() {
    use gpu::soft as layout;
    let mut b = bone(0);
    b.spring.as_mut().unwrap().stretch = 0.99999999;
    let mut flat = bone(0);
    flat.joint = [1e6, 0.0, 0.0];
    flat.tip = [1e6 + 0.01, 0.0, 0.0];
    for invalid in [b, flat] {
        let def = soft::Soft::new(soft::Config { bones: &[invalid], limits: LIMITS }).unwrap();
        assert_eq!(def.prepare_gpu(), Err(gpu::GpuError::Number));
    }
    let bones = [soft::Bone { adds: Some(2), ..bone(0) }, bone(1)];
    let def = soft::Soft::new(soft::Config { bones: &bones, limits: LIMITS }).unwrap();
    let packed = def.prepare_gpu().unwrap();
    let words = packed.words();
    assert!(layout::holds(words, 3));
    assert!(!layout::holds(words, 2));
    for n in 0..words.len() {
        assert!(!layout::holds(&words[..n], 3));
    }
    let first = layout::SOFT_HEADER;
    let second = first + layout::SOFT_BONE_WORDS;
    for (offset, bad) in [
        (layout::SOFT_GAP, 0),
        (layout::SOFT_BONES, u32::MAX),
        (first + layout::BONE_ADDS, 1),
        (first + layout::BONE_AFTER, 0),
        (first + layout::BONE_LIMIT, f32::NAN.to_bits()),
        (first + layout::BONE_STRETCH, 1f32.to_bits()),
        (second + layout::BONE_SLOT, 0),
        (second + layout::BONE_ADDS, 2),
    ] {
        let mut broken = words.to_vec();
        broken[offset as usize] = bad;
        assert!(!layout::holds(&broken, 3), "offset {offset}");
    }
}
