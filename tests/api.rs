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
