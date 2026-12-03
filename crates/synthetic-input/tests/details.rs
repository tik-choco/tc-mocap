use mocap_core::{DetailPoint, HandSide, Joint, Point3, Pose3, Quat, Vec3};
use mocap_synthetic_input::{
    detail::{DetailConfig, HandGesture, canonical_face, hand_curls, hand_points, head_rotation},
    faults::{Fault, FaultKind},
    motion::Motion,
    observe::Observer,
    scenario::{EventKind, ScenarioDescription},
    skeleton::Skeleton,
};

#[test]
fn details_scale_proportionally_with_body_size_without_moving_body() {
    for animate_body_head in [false, true] {
        let config = DetailConfig {
            enabled: true,
            animate_body_head,
        };
        let mut nominal = Motion::Stand.sample(&Skeleton::default(), 1.7);
        config.apply(&mut nominal);
        let nominal_details = nominal.details.as_ref().unwrap();
        for height_m in [0.875, 1.4, 2.25] {
            let mut scaled = Motion::Stand.sample(&Skeleton { height_m }, 1.7);
            let original = scaled.joints;
            config.apply(&mut scaled);
            let ratio = height_m / Skeleton::default().height_m;
            let details = scaled.details.as_ref().unwrap();
            if !animate_body_head {
                assert_eq!(original, scaled.joints);
            }
            for (point, reference) in details.points.iter().zip(nominal_details.points.iter()) {
                assert!((point - reference * ratio).norm() < 1e-12);
            }
            for side in HandSide::BOTH {
                let wrist = if side == HandSide::Left {
                    Joint::LeftWrist
                } else {
                    Joint::RightWrist
                };
                assert_eq!(details.hands[side.index()][0], scaled.joints[wrist.index()]);
                for (point, reference) in details.hands[side.index()]
                    .iter()
                    .zip(nominal_details.hands[side.index()].iter())
                {
                    assert!((point - reference * ratio).norm() < 1e-12);
                }
            }
            let ears = |p: &mocap_synthetic_input::motion::GroundTruth| {
                (p.joints[Joint::LeftEar.index()] + p.joints[Joint::RightEar.index()]) * 0.5
            };
            assert!((ears(&scaled) - ears(&nominal) * ratio).norm() < 1e-12);
            let before = scaled.clone();
            config.apply(&mut scaled);
            for (point, previous) in scaled
                .details
                .as_ref()
                .unwrap()
                .points
                .iter()
                .zip(before.details.as_ref().unwrap().points.iter())
            {
                assert!((point - previous).norm() < 1e-12);
            }
        }
    }
}

#[test]
fn detail_switch_preserves_body_rng_clocks_latency_and_exposure() {
    let mut camera = ScenarioDescription::camera_ring(1, 1, 1.0)
        .unwrap()
        .cameras
        .remove(0);
    camera.stream.pixel_noise_std = 2.0;
    camera.stream.frame_jitter_s = 0.002;
    camera.stream.delivery_jitter_s = 0.005;
    let mut with = Observer::new(71);
    let mut without = Observer::new(71);
    for frame in 0..120 {
        camera.stream.details_enabled = true;
        let a_time = with.exposure_time(&camera.stream, frame as f64 / 30.0);
        let truth = Motion::Stand.sample(&Skeleton::default(), a_time.as_secs_f64());
        let mut a = with.observe(&camera, &truth, frame);
        camera.stream.details_enabled = false;
        let b_time = without.exposure_time(&camera.stream, frame as f64 / 30.0);
        let b = without.observe(&camera, &truth, frame);
        assert_eq!(a_time, b_time);
        assert!(!a.observation.details.is_empty());
        a.observation.details.clear();
        assert_eq!(a, b);
    }
}

#[test]
fn face_projection_matches_rigid_model_and_head_is_additive() {
    let camera = ScenarioDescription::camera_ring(1, 1, 1.0)
        .unwrap()
        .cameras
        .remove(0);
    let mut observer = Observer::new(3);
    let mut truth = Motion::Stand.sample(&Skeleton::default(), 1.7);
    let original = truth.joints;
    DetailConfig::default().apply(&mut truth);
    assert_eq!(original, truth.joints);
    let details = truth.details.as_ref().unwrap();
    assert!((details.head.rotation.angle_to(&head_rotation(1.7))).abs() < 1e-12);
    for (point, local) in canonical_face() {
        assert!(
            (details.points[point.index()]
                - (details.head.position + details.head.rotation * local))
                .norm()
                < 1e-12
        );
    }
    let packet = observer.observe(&camera, &truth, 0);
    for observed in &packet.observation.details {
        let expected = camera
            .model
            .project(&Point3::from(details.points[observed.point.index()]))
            .unwrap();
        assert!((observed.u as f64 - expected.x).abs() < 0.0001);
        assert!((observed.v as f64 - expected.y).abs() < 0.0001);
    }
    DetailConfig {
        enabled: true,
        animate_body_head: true,
    }
    .apply(&mut truth);
    assert_ne!(
        original[Joint::Nose.index()],
        truth.joints[Joint::Nose.index()]
    );
    assert_eq!(
        original[Joint::LeftWrist.index()],
        truth.joints[Joint::LeftWrist.index()]
    );
    assert_eq!(
        truth.joints[Joint::Nose.index()],
        truth.details.as_ref().unwrap().points[DetailPoint::NOSE_TIP.index()]
    );
    DetailConfig {
        enabled: false,
        animate_body_head: false,
    }
    .apply(&mut truth);
    assert!(truth.details.is_none());
}

#[test]
fn hands_articulate_rigid_links_and_point_only_index() {
    let wrist = Pose3 {
        position: Vec3::new(0.5, 1.2, -0.3),
        rotation: Quat::from_euler_angles(0.3, 0.5, -0.2),
    };
    for side in HandSide::BOTH {
        let open = hand_points(side, HandGesture::Open.curls(), wrist);
        let fist = hand_points(side, HandGesture::Fist.curls(), wrist);
        let point = hand_points(side, HandGesture::Point.curls(), wrist);
        assert_eq!(open[0], wrist.position);
        for finger in 0..5 {
            let base = 1 + finger * 4;
            for link in 0..3 {
                let length = |p: &[Vec3; 21]| (p[base + link + 1] - p[base + link]).norm();
                assert!((length(&open) - length(&fist)).abs() < 1e-12);
                assert!((length(&open) - length(&point)).abs() < 1e-12);
            }
        }
        assert_eq!(point[8], open[8]);
        assert!((fist[8] - open[8]).norm() > 0.05);
        assert_eq!(point[12], fist[12]);
    }
    let left = hand_points(HandSide::Left, [0.5; 5], Pose3::identity());
    let right = hand_points(HandSide::Right, [0.5; 5], Pose3::identity());
    for (l, r) in left.iter().zip(right) {
        assert!((l.x + r.x).abs() < 1e-12);
        assert!((l.y - r.y).abs() < 1e-12);
        assert!((l.z - r.z).abs() < 1e-12);
    }
}

#[test]
fn face_dropout_and_hand_swap_are_temporary_and_body_independent() {
    let base = ScenarioDescription::camera_ring(12, 1, 1.0).unwrap();
    let packets = |description: &ScenarioDescription| {
        description
            .replay()
            .unwrap()
            .filter_map(|e| match e.kind {
                EventKind::Observation(p) => Some(*p),
                _ => None,
            })
            .collect::<Vec<_>>()
    };
    let baseline = packets(&base);
    for effect in [FaultKind::FaceDropout, FaultKind::SwapHands] {
        let mut description = base.clone();
        description.faults.push(Fault {
            camera: base.cameras[0].key,
            start_s: 0.25,
            end_s: 0.75,
            effect: effect.clone(),
        });
        let actual = packets(&description);
        for (a, b) in actual.iter().zip(&baseline) {
            assert_eq!(a.observation.joints, b.observation.joints);
            let active = (0.25..0.75).contains(&a.exposure_time.as_secs_f64());
            if !active {
                assert_eq!(a, b);
                continue;
            }
            match effect {
                FaultKind::FaceDropout => {
                    assert!(a.observation.details.iter().all(|d| !d.point.is_face()));
                    assert!(b.observation.details.iter().any(|d| d.point.is_face()));
                }
                FaultKind::SwapHands => {
                    for (swapped, original) in
                        a.observation.details.iter().zip(&b.observation.details)
                    {
                        assert_eq!(swapped.u, original.u);
                        if let Some((side, index)) = original.point.hand_point() {
                            assert_eq!(
                                swapped.point,
                                DetailPoint::hand(HandSide::BOTH[1 - side.index()], index).unwrap()
                            );
                        } else {
                            assert_eq!(swapped.point, original.point);
                        }
                    }
                }
                _ => unreachable!(),
            }
        }
    }
}

#[test]
fn hand_chirality_and_curl_agree_with_anatomical_palm_normal() {
    for rotation in [Quat::identity(), Quat::from_euler_angles(0.3, 0.5, -0.2)] {
        let wrist = Pose3 {
            position: Vec3::new(0.5, 1.2, -0.3),
            rotation,
        };
        for side in HandSide::BOTH {
            let open = hand_points(side, HandGesture::Open.curls(), wrist);
            let fist = hand_points(side, HandGesture::Fist.curls(), wrist);
            // Wrist -> index MCP -> little MCP winds oppositely for anatomical
            // left and right hands. The sided normal points out of the palm.
            let cross = (open[5] - open[0]).cross(&(open[17] - open[0]));
            let normal = (if side == HandSide::Left {
                -cross
            } else {
                cross
            })
            .normalize();
            assert!(normal.dot(&(rotation * -Vec3::z())) > 1.0 - 1e-12);
            let local_thumb = rotation.inverse() * (open[1] - open[0]);
            assert!(local_thumb.x * (if side == HandSide::Left { -1.0 } else { 1.0 }) > 0.0);
            for tip in [4, 8, 12, 16, 20] {
                assert!(
                    (fist[tip] - open[tip]).dot(&normal) > 0.03,
                    "{side:?} fingertip {tip} must curl toward the palm"
                );
            }
        }
    }
}

#[test]
fn hand_cycle_has_fixed_palms_lengths_and_positive_joint_flexion() {
    for side in HandSide::BOTH {
        let open = hand_points(side, HandGesture::Open.curls(), Pose3::identity());
        // One complete 12 s gesture cycle, including intermediate gestures and
        // both endpoints. Measure angles from Cartesian truth rather than using
        // any estimator model or extracting its fitted parameters.
        for frame in 0..=360 {
            let curls = hand_curls(frame as f64 / 30.0, side);
            let hand = hand_points(side, curls, Pose3::identity());
            assert!(hand.iter().flatten().all(|v| v.is_finite()));
            assert_eq!(hand[0], Vec3::zeros());
            for (finger, curl) in curls.into_iter().enumerate() {
                let root = 1 + finger * 4;
                assert_eq!(hand[root], open[root]);
                let mut incoming = (open[root + 1] - open[root]).normalize();
                let hinge = incoming.cross(&-Vec3::z()).normalize();
                let mut total_flexion = 0.0;
                for (link, maximum_flexion) in [0.9, 0.9, 0.55].into_iter().enumerate() {
                    let edge = hand[root + link + 1] - hand[root + link];
                    let rest_edge = open[root + link + 1] - open[root + link];
                    assert!((edge.norm() - rest_edge.norm()).abs() < 1e-12);
                    let outgoing = edge.normalize();
                    let signed_flexion = incoming
                        .cross(&outgoing)
                        .dot(&hinge)
                        .atan2(incoming.dot(&outgoing));
                    assert!((signed_flexion - maximum_flexion * curl).abs() < 1e-12);
                    assert!(outgoing.dot(&hinge).abs() < 1e-12);
                    total_flexion += signed_flexion;
                    incoming = outgoing;
                }
                assert!((total_flexion - 2.35 * curl).abs() < 1e-12);
            }
        }
    }
}

#[test]
fn hand_truth_commutes_with_arbitrary_rigid_wrist_motion() {
    for side in HandSide::BOTH {
        for time_s in [0.0, 1.25, 4.0, 7.5, 8.0, 11.9, 12.0] {
            let curls = hand_curls(time_s, side);
            let local = hand_points(side, curls, Pose3::identity());
            for wrist in [
                Pose3 {
                    position: Vec3::new(-0.7, 1.2, 0.4),
                    rotation: Quat::from_euler_angles(-0.8, 1.1, -2.7),
                },
                Pose3 {
                    position: Vec3::new(0.1, -0.4, -0.8),
                    rotation: Quat::from_axis_angle(&Vec3::y_axis(), std::f64::consts::PI),
                },
            ] {
                let world = hand_points(side, curls, wrist);
                for (a, b) in world.into_iter().zip(local) {
                    let recovered = wrist.rotation.inverse() * (a - wrist.position);
                    assert!((recovered - b).norm() < 1e-12);
                }
            }
        }
    }
}

#[test]
fn detail_noise_dropout_and_occlusion_are_validated_and_body_independent() {
    let mut camera = ScenarioDescription::camera_ring(2, 1, 1.0)
        .unwrap()
        .cameras
        .remove(0);
    let truth = Motion::Stand.sample(&Skeleton::default(), 2.0);
    let baseline = Observer::new(5).observe(&camera, &truth, 0);
    camera.stream.face_pixel_noise_std = Some(3.0);
    camera.stream.hand_pixel_noise_std = Some(5.0);
    let noisy = Observer::new(5).observe(&camera, &truth, 0);
    assert_eq!(noisy.observation.joints, baseline.observation.joints);
    assert_ne!(noisy.observation.details, baseline.observation.details);
    camera.stream.detail_occlusion_radius_px = 200.0;
    let occluded = Observer::new(5).observe(&camera, &truth, 0);
    assert!(occluded.observation.details.len() < noisy.observation.details.len());
    camera.stream.detail_dropout = 1.0;
    let missing = Observer::new(5).observe(&camera, &truth, 0);
    assert!(missing.observation.details.is_empty());
    assert_eq!(missing.observation.joints, baseline.observation.joints);
    camera.stream.detail_dropout = f64::NAN;
    assert!(camera.stream.validate().is_err());
    camera.stream.detail_dropout = 0.0;
    camera.stream.hand_pixel_noise_std = Some(-1.0);
    assert!(camera.stream.validate().is_err());
}
