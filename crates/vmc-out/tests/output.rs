use mocap_body_fusion::JointPose;
use mocap_core::{HandEstimate, HandSide, HeadEstimate, HeadSource};
use mocap_core::{HostTime, JOINT_COUNT, Joint, Pose3, Quat, TrackingMode, TrackingQuality, Vec3};
use mocap_privacy_policy::{Destination, Policy, Purpose};
use mocap_vmc_out::*;
use rosc::{OscMessage, OscPacket, OscType};
use std::net::UdpSocket;
use std::time::{Duration, Instant};

fn head(q: Quat, source: HeadSource) -> HeadEstimate {
    HeadEstimate {
        rotation: q,
        source,
        quality: TrackingQuality::Good,
        mode: TrackingMode::Monocular,
        time: HostTime(0),
        observation_age_s: 0.,
    }
}

// Open normalized hand; flexion bends toward the palm (-Y) on both sides.
fn hand(side: HandSide, angles: [[f64; 3]; 5]) -> HandEstimate {
    let sign = if side == HandSide::Left { -1. } else { 1. };
    let wrist = Vec3::new(sign * 0.75, 1.32, 0.);
    let mut points = [None; 21];
    points[0] = Some(wrist);
    for (finger, flex) in angles.into_iter().enumerate() {
        let rest = Vec3::new(sign, 0., if finger == 0 { -1. } else { 0. }).normalize();
        let mut p = wrist
            + Vec3::new(
                sign * if finger == 0 { 0.025 } else { 0.08 },
                0.,
                if finger == 0 {
                    -0.05
                } else {
                    (finger as f64 - 2.) * 0.025
                },
            );
        points[1 + 4 * finger] = Some(p);
        let mut q = Quat::identity();
        for (segment, degrees) in flex.into_iter().enumerate() {
            q *= Quat::from_axis_angle(
                &nalgebra::Unit::new_normalize(rest.cross(&-Vec3::y())),
                degrees.to_radians(),
            );
            p += q * rest * [0.045, 0.03, 0.02][segment];
            points[2 + 4 * finger + segment] = Some(p);
        }
    }
    HandEstimate {
        side,
        points,
        quality: TrackingQuality::Good,
        mode: TrackingMode::MultiView,
        time: HostTime(0),
        observation_age_s: 0.,
    }
}

#[test]
fn detail_head_priority_and_neck_split_preserve_total_yaw_pitch_roll() {
    let q = Quat::from_euler_angles(0.3, -0.5, 0.2);
    let mut solver = HumanoidSolver::default();
    let face = head(q, HeadSource::Face);
    let f = solver.solve_details(&t_pose(), None, Some(&face), &[None, None]);
    close(head_rotation(&f), coords::reflect_rotation(q));
    close(
        bone(&f, Bone::Neck).rotation,
        coords::reflect_rotation(Quat::identity().slerp(&q, 0.4)),
    );
    close(
        bone(&f, Bone::Head).rotation,
        coords::reflect_rotation(Quat::identity().slerp(&q, 0.6)),
    );
    assert_eq!(bone(&f, Bone::Head).source, BoneSource::Measured);
    let body = head(q, HeadSource::Body);
    let f = solver.solve_details(&t_pose(), None, Some(&body), &[None, None]);
    assert_eq!(bone(&f, Bone::Head).source, BoneSource::Inferred);
    let vr = VrOverrides {
        head: Some(Pose3::identity()),
        ..Default::default()
    };
    let f = solver.solve_details(&t_pose(), Some(&vr), Some(&face), &[None, None]);
    close(head_rotation(&f), Quat::identity());
    let mut lost = face;
    lost.quality = TrackingQuality::Lost;
    close(
        head_rotation(&solver.solve_details(&t_pose(), None, Some(&lost), &[None, None])),
        Quat::identity(),
    );
}

#[test]
fn open_fist_and_point_fingers_are_parent_local_and_mirrored() {
    // Rest offsets are emitted in Unity LH even though the estimator consumes RH points.
    assert!(NormalizedRest::default().positions[Bone::LeftThumbIntermediate as usize].z > 0.);
    for angles in [
        [[0.; 3]; 5],
        [[70., 90., 60.]; 5],
        [
            [70., 90., 60.],
            [0.; 3],
            [70., 90., 60.],
            [70., 90., 60.],
            [70., 90., 60.],
        ],
    ] {
        let hands = [
            Some(hand(HandSide::Left, angles)),
            Some(hand(HandSide::Right, angles)),
        ];
        let f = HumanoidSolver::default().solve_details(&t_pose(), None, None, &hands);
        assert_eq!(f.bones.len(), 48);
        for (finger, expected_angles) in angles.iter().enumerate() {
            for (segment, expected_angle) in expected_angles.iter().enumerate() {
                let left = bone(&f, Bone::ALL[18 + finger * 3 + segment]);
                let right = bone(&f, Bone::ALL[33 + finger * 3 + segment]);
                let q = left.rotation.quaternion();
                close(
                    right.rotation,
                    Quat::new_unchecked(nalgebra::Quaternion::new(q.w, q.i, -q.j, -q.k)),
                );
                assert!((left.rotation.angle().to_degrees() - expected_angle).abs() < 1e-6);
                assert_eq!(left.source, BoneSource::Measured);
            }
        }
    }
}

#[test]
fn palm_rotation_replaces_forearm_and_vr_still_wins() {
    let q = Quat::from_euler_angles(0.3, 0.4, -0.2);
    let mut h = hand(HandSide::Left, [[0.; 3]; 5]);
    let wrist = h.points[0].unwrap();
    for p in h.points.iter_mut().flatten() {
        *p = wrist + q * (*p - wrist);
    }
    let mut solver = HumanoidSolver::default();
    let f = solver.solve_details(&t_pose(), None, None, &[Some(h), None]);
    close(
        bone(&f, Bone::LeftHand).rotation,
        coords::reflect_rotation(q),
    );
    for p in f.bones.iter().filter(|p| p.bone.finger().is_some()) {
        close(p.rotation, Quat::identity());
    }
    let vr = VrOverrides {
        left_wrist: Some(Pose3::identity()),
        ..Default::default()
    };
    let f = solver.solve_details(&t_pose(), Some(&vr), None, &[Some(h), None]);
    close(bone(&f, Bone::LeftHand).rotation, Quat::identity());
}

#[test]
fn finger_rest_directions_follow_unity_rest_offsets() {
    let mut rest = NormalizedRest::default();
    let mut h = hand(HandSide::Left, [[0.; 3]; 5]);
    let direction = Vec3::new(-1., 0.2, -0.3).normalize();
    rest.positions[Bone::LeftIndexIntermediate as usize] =
        coords::reflect_position(direction) * 0.035;
    rest.positions[Bone::LeftIndexDistal as usize] = coords::reflect_position(direction) * 0.025;
    let base = h.points[5].unwrap();
    for (offset, p) in h.points[6..=8].iter_mut().enumerate() {
        *p = Some(base + direction * [0.045, 0.075, 0.095][offset]);
    }
    let f =
        HumanoidSolver::new(rest)
            .unwrap()
            .solve_details(&t_pose(), None, None, &[Some(h), None]);
    for b in [
        Bone::LeftIndexProximal,
        Bone::LeftIndexIntermediate,
        Bone::LeftIndexDistal,
    ] {
        close(bone(&f, b).rotation, Quat::identity());
    }
}

#[test]
fn incomplete_lost_nonfinite_and_degenerate_fingers_are_omitted() {
    let mut h = hand(HandSide::Left, [[0.; 3]; 5]);
    for bad in [None, Some(Vec3::new(f64::NAN, 0., 0.)), h.points[9]] {
        h.points[10] = bad;
        let f = HumanoidSolver::default().solve_details(&t_pose(), None, None, &[Some(h), None]);
        let fingers: Vec<_> = f.bones.iter().filter_map(|p| p.bone.finger()).collect();
        assert_eq!(fingers.len(), 12);
        assert!(
            fingers
                .iter()
                .all(|(side, finger, _)| *side == HandSide::Left && *finger != 2)
        );
    }
    h.quality = TrackingQuality::Lost;
    let f = HumanoidSolver::default().solve_details(&t_pose(), None, None, &[Some(h), None]);
    assert!(f.bones.iter().all(|p| p.bone.finger().is_none()));
    let mut h = hand(HandSide::Left, [[0.; 3]; 5]);
    h.points[5] = None; // One missing palm anchor must not hide the other visible fingers.
    let f = HumanoidSolver::default().solve_details(&t_pose(), None, None, &[Some(h), None]);
    let fingers: Vec<_> = f
        .bones
        .iter()
        .filter(|p| p.bone.finger().is_some())
        .collect();
    assert_eq!(fingers.len(), 12);
    assert!(
        fingers
            .iter()
            .all(|p| p.bone.finger().unwrap().1 != 1 && p.source == BoneSource::Inferred)
    );
}

#[test]
fn full_detail_frame_splits_with_all_thirty_fingers_once() {
    let hands = [
        Some(hand(HandSide::Left, [[0.; 3]; 5])),
        Some(hand(HandSide::Right, [[0.; 3]; 5])),
    ];
    let f = HumanoidSolver::default().solve_details(&t_pose(), None, None, &hands);
    assert!(matches!(encode_frame(&f, 1.), Err(VmcError::NeedsSplit)));
    let packets = encode_frame_bundles(&f, 1.).unwrap();
    assert!(packets.len() >= 4);
    let mut names = std::collections::BTreeSet::new();
    for bytes in packets {
        assert!(bytes.len() <= MAX_DATAGRAM_BYTES);
        for m in messages(&bytes)
            .into_iter()
            .filter(|m| m.addr == "/VMC/Ext/Bone/Pos")
        {
            let OscType::String(name) = &m.args[0] else {
                panic!("bone name");
            };
            assert!(names.insert(name.clone()));
        }
    }
    assert_eq!(names.len(), 48);
    for b in Bone::ALL {
        assert!(names.contains(b.name()));
    }
}

#[test]
fn finger_hyperextension_and_excess_flexion_are_limited() {
    for (angle, limit) in [(-70., 20.), (150., 100.)] {
        let h = hand(HandSide::Left, [[angle, 0., 0.]; 5]);
        let f = HumanoidSolver::default().solve_details(&t_pose(), None, None, &[Some(h), None]);
        // Proximal joints cannot follow the impossible input; later joints also remain bounded.
        for finger in 0..5 {
            let p = bone(&f, Bone::ALL[18 + 3 * finger]);
            assert!((p.rotation.angle().to_degrees() - limit).abs() < 1e-6);
        }
        for p in f.bones.iter().filter(|p| p.bone.finger().is_some()) {
            assert!(p.rotation.angle().to_degrees() <= 101.);
        }
    }
    let mut h = hand(HandSide::Left, [[0.; 3]; 5]);
    // Excess proximal abduction with subsequent segments continuing that direction.
    let base = h.points[5].unwrap();
    let q = Quat::from_axis_angle(&Vec3::y_axis(), 60_f64.to_radians());
    for p in &mut h.points[6..=8] {
        *p = p.map(|p| base + q * (p - base));
    }
    let f = HumanoidSolver::default().solve_details(&t_pose(), None, None, &[Some(h), None]);
    assert!(
        (bone(&f, Bone::LeftIndexProximal)
            .rotation
            .angle()
            .to_degrees()
            - 20.)
            .abs()
            < 1e-6
    );
}

fn t_pose() -> [JointPose; JOINT_COUNT] {
    let positions = [
        [0., 1.65, -0.1],
        [-0.03, 1.68, -0.05],
        [0.03, 1.68, -0.05],
        [-0.08, 1.65, 0.],
        [0.08, 1.65, 0.],
        [-0.2, 1.32, 0.],
        [0.2, 1.32, 0.],
        [-0.5, 1.32, 0.],
        [0.5, 1.32, 0.],
        [-0.75, 1.32, 0.],
        [0.75, 1.32, 0.],
        [-0.1, 0.9, 0.],
        [0.1, 0.9, 0.],
        [-0.1, 0.45, 0.],
        [0.1, 0.45, 0.],
        [-0.1, 0., 0.],
        [0.1, 0., 0.],
        [-0.09, 0., -0.2],
        [-0.11, 0., -0.2],
        [-0.1, 0., 0.05],
        [0.09, 0., -0.2],
        [0.11, 0., -0.2],
        [0.1, 0., 0.05],
        [-0.1, 0., -0.2],
        [0.1, 0., -0.2],
    ];
    std::array::from_fn(|i| JointPose {
        joint: Joint::ALL[i],
        position: Some(Vec3::from(positions[i])),
        quality: TrackingQuality::Good,
        mode: TrackingMode::MultiView,
        observation_time: Some(HostTime(0)),
        reprojection_error_px: 0.,
        views: 2,
    })
}

fn solve(j: &[JointPose; JOINT_COUNT]) -> HumanoidFrame {
    HumanoidSolver::default().solve(j, None)
}
fn bone(f: &HumanoidFrame, b: Bone) -> &BonePose {
    f.bones
        .iter()
        .find(|p| p.bone == b)
        .expect("available bone")
}
fn head_rotation(f: &HumanoidFrame) -> Quat {
    bone(f, Bone::Neck).rotation * bone(f, Bone::Head).rotation
}
fn close(q: Quat, expected: Quat) {
    let error = q.angle_to(&expected).to_degrees();
    assert!(error < 1., "rotation error {error} degrees");
}
fn messages(bytes: &[u8]) -> Vec<OscMessage> {
    let (remaining, packet) = rosc::decoder::decode_udp(bytes).expect("valid OSC");
    assert!(remaining.is_empty());
    let OscPacket::Bundle(b) = packet else {
        panic!("bundle required")
    };
    assert_eq!((b.timetag.seconds, b.timetag.fractional), (0, 1));
    b.content
        .into_iter()
        .map(|p| match p {
            OscPacket::Message(m) => m,
            _ => panic!("flat bundle"),
        })
        .collect()
}

#[test]
fn t_pose_has_identity_locals_and_rest_translations() {
    let f = solve(&t_pose());
    assert_eq!(f.bones.len(), 18);
    close(f.root.unwrap().rotation, Quat::identity());
    assert_eq!(f.root.unwrap().position, Vec3::new(0., 0.9, 0.));
    for p in f.bones {
        close(p.rotation, Quat::identity());
        assert_eq!(
            p.position,
            NormalizedRest::default().positions[p.bone as usize]
        );
    }
}

#[test]
fn arm_raise_and_elbow_bend_are_parent_local() {
    let mut j = t_pose();
    let sh = j[5].position.unwrap();
    j[7].position = Some(sh + Vec3::new(0., 0.3, 0.));
    j[9].position = Some(sh + Vec3::new(0., 0.55, 0.));
    let f = solve(&j);
    close(
        bone(&f, Bone::LeftUpperArm).rotation,
        Quat::from_axis_angle(&Vec3::z_axis(), -std::f64::consts::FRAC_PI_2),
    );
    close(bone(&f, Bone::LeftLowerArm).rotation, Quat::identity());
    j[9].position = Some(j[7].position.unwrap() + Vec3::new(0., 0., -0.25));
    close(
        bone(&solve(&j), Bone::LeftLowerArm).rotation,
        Quat::from_axis_angle(&Vec3::y_axis(), std::f64::consts::FRAC_PI_2),
    );
}

#[test]
fn knee_bend_is_local_and_whole_body_yaw_is_only_on_root() {
    let mut j = t_pose();
    for i in [15, 17, 18, 19, 23] {
        j[i].position = j[i].position.map(|p| p + Vec3::new(0., 0.45, 0.45));
    }
    let f = solve(&j);
    close(bone(&f, Bone::LeftUpperLeg).rotation, Quat::identity());
    close(
        bone(&f, Bone::LeftLowerLeg).rotation,
        Quat::from_axis_angle(&Vec3::x_axis(), std::f64::consts::FRAC_PI_2),
    );
    let q = Quat::from_axis_angle(&Vec3::y_axis(), -std::f64::consts::FRAC_PI_2);
    let mut j = t_pose();
    for p in &mut j {
        p.position = p.position.map(|p| q * p + Vec3::new(2., 0., -3.));
    }
    let f = solve(&j);
    close(f.root.unwrap().rotation, coords::reflect_rotation(q));
    assert!((f.root.unwrap().position - Vec3::new(2., 0.9, 3.)).norm() < 1e-9);
    for p in &f.bones {
        close(p.rotation, Quat::identity());
    }
}

#[test]
fn torso_yaw_is_relative_to_pelvis() {
    let mut j = t_pose();
    let q = Quat::from_axis_angle(&Vec3::y_axis(), -30_f64.to_radians());
    for p in &mut j[..11] {
        p.position = p.position.map(|p| q * p);
    }
    let f = solve(&j);
    close(f.root.unwrap().rotation, Quat::identity());
    close(bone(&f, Bone::Chest).rotation, coords::reflect_rotation(q));
    close(bone(&f, Bone::UpperChest).rotation, Quat::identity());
}

#[test]
fn nose_and_ears_measure_head_pitch() {
    let mut j = t_pose();
    let centre = (j[3].position.unwrap() + j[4].position.unwrap()) * 0.5;
    let q = Quat::from_axis_angle(&Vec3::x_axis(), 30_f64.to_radians());
    j[0].position = j[0].position.map(|p| centre + q * (p - centre));
    close(head_rotation(&solve(&j)), coords::reflect_rotation(q));
    j[0].quality = TrackingQuality::Lost;
    assert_eq!(bone(&solve(&j), Bone::Head).source, BoneSource::Inferred);
}

#[test]
fn missing_legs_are_omitted_without_losing_arms() {
    let mut j = t_pose();
    for p in &mut j[13..] {
        p.quality = TrackingQuality::Lost;
    }
    let f = solve(&j);
    for b in [
        Bone::LeftUpperLeg,
        Bone::LeftLowerLeg,
        Bone::LeftFoot,
        Bone::RightUpperLeg,
        Bone::RightLowerLeg,
        Bone::RightFoot,
    ] {
        assert!(!f.bones.iter().any(|p| p.bone == b));
    }
    assert_eq!(bone(&f, Bone::LeftUpperArm).source, BoneSource::Measured);
    assert!(
        !messages(&encode_frame(&f, 0.).unwrap())
            .iter()
            .any(|m| m.args.first() == Some(&OscType::String("LeftUpperLeg".into())))
    );
    for p in &mut j[11..] {
        p.position = None;
        p.quality = TrackingQuality::Lost;
    }
    let f = solve(&j);
    assert!(f.root.is_none());
    assert!(!f.bones.iter().any(|p| p.bone == Bone::Hips));
    assert_eq!(bone(&f, Bone::LeftUpperArm).source, BoneSource::Inferred);
}

#[test]
fn mirror_symmetry_and_evidence_provenance() {
    let mut j = t_pose();
    j[7].position = Some(Vec3::new(-0.35, 1.55, -0.1));
    j[9].position = Some(Vec3::new(-0.45, 1.7, -0.2));
    let f = solve(&j);
    let mut mirror = j;
    for id in Joint::ALL {
        mirror[id.index()].position = j[id.mirrored().index()]
            .position
            .map(|p| Vec3::new(-p.x, p.y, p.z));
    }
    let other = solve(&mirror);
    let q = bone(&f, Bone::LeftUpperArm).rotation.quaternion();
    close(
        bone(&other, Bone::RightUpperArm).rotation,
        Quat::new_unchecked(nalgebra::Quaternion::new(q.w, q.i, -q.j, -q.k)),
    );
    for mode in [
        TrackingMode::Monocular,
        TrackingMode::Predicted,
        TrackingMode::Inferred,
    ] {
        j[7].mode = mode;
        assert_eq!(
            bone(&solve(&j), Bone::LeftUpperArm).source,
            BoneSource::Inferred
        );
    }
    j[7].mode = TrackingMode::MultiView;
    j[7].quality = TrackingQuality::Degraded;
    assert_eq!(
        bone(&solve(&j), Bone::LeftUpperArm).source,
        BoneSource::Inferred
    );
}

#[test]
fn degenerate_nonfinite_and_mislabelled_inputs_are_safe() {
    for v in [
        Vec3::zeros(),
        Vec3::new(f64::NAN, 0., 0.),
        Vec3::new(f64::INFINITY, 0., 0.),
    ] {
        let mut j = t_pose();
        for p in &mut j {
            p.position = Some(v);
        }
        let f = solve(&j);
        assert!(f.root.is_none());
        assert!(f.bones.is_empty());
        assert!(!f.status.tracking);
        assert!(encode_frame_bundles(&f, 0.).is_ok());
    }
    let mut j = t_pose();
    j[7].joint = Joint::RightElbow;
    assert!(!solve(&j).bones.iter().any(|p| p.bone == Bone::LeftUpperArm));
    let mut j = t_pose();
    j[7].position = j[5].position;
    let f = solve(&j);
    assert!(!f.bones.iter().any(|p| p.bone == Bone::LeftUpperArm));
    for p in f.bones {
        assert!(p.rotation.coords.iter().all(|v| v.is_finite()));
    }
}

#[test]
fn hemispheres_stay_continuous_across_half_turns() {
    let mut solver = HumanoidSolver::default();
    let mut previous = None;
    for degrees in 150..=210 {
        let q = Quat::from_axis_angle(&Vec3::y_axis(), f64::from(degrees).to_radians());
        let mut j = t_pose();
        for p in &mut j {
            p.position = p.position.map(|p| q * p);
        }
        let root = solver.solve(&j, None).root.unwrap().rotation;
        if let Some(p) = previous {
            assert!(root.coords.dot(&p) > 0.);
        }
        previous = Some(root.coords);
    }
    let q = Quat::from_axis_angle(&Vec3::y_axis(), 0.3);
    let mut vr = VrOverrides {
        head: Some(Pose3 {
            position: Vec3::zeros(),
            rotation: q,
        }),
        ..VrOverrides::default()
    };
    let a = solver.solve(&t_pose(), Some(&vr));
    vr.head.as_mut().unwrap().rotation = Quat::new_unchecked(-q.into_inner());
    let b = solver.solve(&t_pose(), Some(&vr));
    assert!(
        bone(&a, Bone::Head)
            .rotation
            .coords
            .dot(&bone(&b, Bone::Head).rotation.coords)
            > 0.
    );
    solver.reset();
}

#[test]
fn vr_orientations_are_reflected_once_and_invalid_overrides_ignored() {
    let q = Quat::from_axis_angle(&Vec3::y_axis(), -0.5);
    let mut vr = VrOverrides {
        head: Some(Pose3 {
            position: Vec3::zeros(),
            rotation: q,
        }),
        left_wrist: Some(Pose3 {
            position: Vec3::zeros(),
            rotation: q,
        }),
        right_wrist: None,
    };
    let f = HumanoidSolver::default().solve(&t_pose(), Some(&vr));
    close(head_rotation(&f), coords::reflect_rotation(q));
    close(
        bone(&f, Bone::LeftHand).rotation,
        coords::reflect_rotation(q),
    );
    vr.head.as_mut().unwrap().rotation =
        Quat::new_unchecked(nalgebra::Quaternion::new(f64::NAN, 0., 0., 0.));
    close(
        bone(
            &HumanoidSolver::default().solve(&t_pose(), Some(&vr)),
            Bone::Head,
        )
        .rotation,
        Quat::identity(),
    );
}

#[test]
fn conversion_matches_bridge_on_deterministic_random_inputs() {
    let mut seed = 1234567_u64;
    let mut random = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
        (seed >> 11) as f64 / (1_u64 << 53) as f64 * 2. - 1.
    };
    for _ in 0..500 {
        let p = Vec3::new(random(), random(), random());
        let q = Quat::from_scaled_axis(Vec3::new(random(), random(), random()) * 6.);
        assert_eq!(
            coords::reflect_position(p),
            mocap_vrchat_bridge::coords::reflect_position(p)
        );
        assert!(
            coords::reflect_rotation(q).angle_to(&mocap_vrchat_bridge::coords::reflect_rotation(q))
                < 1e-8
        );
    }
}

#[test]
fn rest_and_height_parameters_are_validated() {
    assert_eq!(
        normalize_height(Vec3::new(1., 1., 1.), Vec3::new(1., 0., 1.), 2., 1.).unwrap(),
        Vec3::new(1., 0.5, 1.)
    );
    for height in [0., -1., f64::NAN, f64::INFINITY] {
        assert!(normalize_height(Vec3::zeros(), Vec3::zeros(), height, 1.).is_err());
    }
    let mut rest = NormalizedRest::default();
    rest.positions[0].y = 1.;
    assert!(HumanoidSolver::new(rest).is_err());
    let mut rest = NormalizedRest::default();
    rest.positions[3].y = f64::NAN;
    assert!(HumanoidSolver::new(rest).is_err());
    let mut rest = NormalizedRest::default();
    rest.positions[7].x = -0.4;
    assert_eq!(
        bone(
            &HumanoidSolver::new(rest).unwrap().solve(&t_pose(), None),
            Bone::LeftLowerArm
        )
        .position
        .x,
        -0.4
    );
}

#[test]
fn osc_types_order_and_status_are_explicit() {
    let f = HumanoidFrame {
        root: Some(Pose3 {
            position: Vec3::new(1., 2., 3.),
            rotation: Quat::identity(),
        }),
        status: VmcStatus {
            loaded: true,
            calibration: CalibrationState::Calibrated,
            tracking: false,
        },
        bones: vec![BonePose {
            bone: Bone::Hips,
            position: Vec3::zeros(),
            rotation: Quat::identity(),
            source: BoneSource::Measured,
        }],
        ..HumanoidFrame::default()
    };
    let m = messages(&encode_frame(&f, 1.25).unwrap());
    assert_eq!(
        m.iter().map(|m| m.addr.as_str()).collect::<Vec<_>>(),
        [
            "/VMC/Ext/OK",
            "/VMC/Ext/T",
            "/VMC/Ext/Root/Pos",
            "/VMC/Ext/Bone/Pos"
        ]
    );
    assert_eq!(
        m[0].args,
        vec![
            OscType::Int(1),
            OscType::Int(3),
            OscType::Int(0),
            OscType::Int(0)
        ]
    );
    assert_eq!(m[1].args, vec![OscType::Float(1.25)]);
    assert_eq!(
        m[2].args,
        vec![
            OscType::String("root".into()),
            OscType::Float(1.),
            OscType::Float(2.),
            OscType::Float(3.),
            OscType::Float(0.),
            OscType::Float(0.),
            OscType::Float(0.),
            OscType::Float(1.)
        ]
    );
    assert_eq!(m[3].args[0], OscType::String("Hips".into()));
}

#[test]
fn splitting_keeps_all_messages_once_under_the_udp_limit() {
    let f = solve(&t_pose());
    assert!(matches!(encode_frame(&f, 0.), Err(VmcError::NeedsSplit)));
    let packets = encode_frame_bundles(&f, 0.).unwrap();
    assert!(packets.len() > 1);
    assert!(packets.iter().all(|p| p.len() <= MAX_DATAGRAM_BYTES));
    let m: Vec<_> = packets.iter().flat_map(|p| messages(p)).collect();
    assert_eq!(m.len(), 3 + f.bones.len());
    let names: Vec<_> = m
        .iter()
        .filter(|m| m.addr == "/VMC/Ext/Bone/Pos")
        .map(|m| m.args[0].clone())
        .collect();
    assert_eq!(
        names,
        f.bones
            .iter()
            .map(|p| OscType::String(p.bone.name().into()))
            .collect::<Vec<_>>()
    );
}

#[test]
fn encoder_rejects_bad_values_and_omits_lost_messages() {
    let mut f = solve(&t_pose());
    for time in [-1., f32::NAN, f32::INFINITY] {
        assert!(encode_frame_bundles(&f, time).is_err());
    }
    f.bones[0].rotation = Quat::new_unchecked(nalgebra::Quaternion::new(2., 0., 0., 0.));
    assert!(encode_frame_bundles(&f, 0.).is_err());
    f.bones[0].source = BoneSource::Lost;
    assert!(encode_frame_bundles(&f, 0.).is_ok());
    f.bones.push(f.bones[1]);
    assert!(encode_frame_bundles(&f, 0.).is_err());
}

#[test]
fn rate_limit_has_no_sleep_and_rejects_backwards_time() {
    assert!(RateLimiter::new(0).is_err());
    assert!(RateLimiter::new(61).is_err());
    let mut gate = RateLimiter::new(60).unwrap();
    let now = Instant::now();
    assert!(gate.allow(now));
    assert!(!gate.allow(now));
    assert!(!gate.allow(now - Duration::from_millis(1)));
    assert!(!gate.allow(now + Duration::from_millis(16)));
    assert!(gate.allow(now + Duration::from_millis(17)));
}

#[test]
fn explicit_osc_policy_and_local_binding_are_required() {
    assert!(VmcSink::loopback("192.0.2.1:39539".parse().unwrap(), 60).is_err());
    assert!(VmcSink::loopback("127.0.0.1:0".parse().unwrap(), 60).is_err());
    let d = Destination {
        addr: "192.0.2.1:39539".parse().unwrap(),
        peer: None,
        purpose: Purpose::OscPcvr,
    };
    assert!(AuthorizedDestination::new(&Policy::default(), d).is_err());
    let d = Destination {
        addr: "127.0.0.1:39539".parse().unwrap(),
        peer: None,
        purpose: Purpose::LocalHttpServerBind,
    };
    assert!(AuthorizedDestination::new(&Policy::default(), d).is_err());
    let d = Destination {
        purpose: Purpose::VmcOutput,
        ..d
    };
    let approved = AuthorizedDestination::new(&Policy::default(), d).unwrap();
    assert!(VmcSink::approved("0.0.0.0:0".parse().unwrap(), approved, 60).is_err());
}

#[test]
fn loopback_round_trip_and_rate_gate() {
    let receiver = UdpSocket::bind("127.0.0.1:0").unwrap();
    receiver
        .set_read_timeout(Some(Duration::from_secs(2)))
        .unwrap();
    let mut sender = VmcSink::loopback(receiver.local_addr().unwrap(), 1).unwrap();
    assert!(sender.local_addr().unwrap().ip().is_loopback());
    let f = solve(&t_pose());
    let expected = encode_frame_bundles(&f, 0.5).unwrap();
    assert_eq!(sender.send(&f, 0.5).unwrap(), expected.len());
    assert_eq!(sender.send(&f, 0.5).unwrap(), 0);
    let mut buffer = [0_u8; 2048];
    for packet in expected {
        let (n, source) = receiver.recv_from(&mut buffer).unwrap();
        assert_eq!(&buffer[..n], packet);
        assert_eq!(source, sender.local_addr().unwrap());
    }
}
