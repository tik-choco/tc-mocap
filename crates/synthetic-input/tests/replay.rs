use mocap_core::{ClockId, HostTime, Joint, Point3, Quat, Vec3, VrDevice, VrPoseSource};
use mocap_synthetic_input::{
    faults::{Fault, FaultKind, FaultPhase, InvalidValues},
    motion::{Foot, Motion},
    observe::{ClockConfig, ObservationPacket, Observer},
    rig::{Resolution, looking_at, ring},
    scenario::{EventKind, ScenarioDescription},
    skeleton::Skeleton,
    vr::{VrConfig, VrGenerator, VrReplaySource},
};
use std::time::{Duration, Instant};

fn fixture() -> ScenarioDescription {
    let mut description = ScenarioDescription::camera_ring(42, 1, 1.0).unwrap();
    description.vr = None;
    description.cameras[0].stream.fps = 20.0;
    description
}

fn observations(description: &ScenarioDescription) -> Vec<ObservationPacket> {
    description
        .replay()
        .unwrap()
        .filter_map(|event| match event.kind {
            EventKind::Observation(packet) => Some(*packet),
            _ => None,
        })
        .collect()
}

fn fault(description: &mut ScenarioDescription, effect: FaultKind) {
    description.faults.push(Fault {
        camera: description.cameras[0].key,
        start_s: 0.25,
        end_s: 0.75,
        effect,
    });
}

fn at(packets: &[ObservationPacket], time: f64) -> &ObservationPacket {
    packets
        .iter()
        .find(|p| p.exposure_time == HostTime::from_secs_f64(time))
        .unwrap()
}

#[test]
fn seed_is_deterministic_and_changes_noisy_output() {
    let mut description = ScenarioDescription::camera_ring(42, 4, 0.5).unwrap();
    for camera in &mut description.cameras {
        camera.stream.pixel_noise_std = 1.5;
        camera.stream.dropout[Joint::LeftWrist.index()] = 0.4;
        camera.stream.frame_jitter_s = 0.001;
        camera.stream.delivery_jitter_s = 0.005;
    }
    description.vr.as_mut().unwrap().position_noise_std_m = 0.001;
    let first: Vec<_> = description.replay().unwrap().collect();
    assert_eq!(first, description.replay().unwrap().collect::<Vec<_>>());
    description.seed += 1;
    assert_ne!(first, description.replay().unwrap().collect::<Vec<_>>());
}

#[test]
fn standing_contact_floor_scale_and_bone_lengths() {
    for height in [0.8, 1.75, 2.2] {
        let skeleton = Skeleton::new(height).unwrap();
        let pose = Motion::Stand.sample(&skeleton, 3.0);
        assert_eq!(pose.contact, [true; 2]);
        for joint in [
            Joint::LeftHeel,
            Joint::RightHeel,
            Joint::LeftBigToe,
            Joint::RightBigToe,
        ] {
            assert!(pose.joints[joint.index()].y.abs() < 1e-12);
        }
        for [a, b] in [
            [Joint::LeftHip, Joint::LeftKnee],
            [Joint::LeftKnee, Joint::LeftAnkle],
            [Joint::RightHip, Joint::RightKnee],
            [Joint::RightKnee, Joint::RightAnkle],
        ] {
            assert!(
                ((pose.joints[a.index()] - pose.joints[b.index()]).norm() - 0.255 * height).abs()
                    < 1e-12
            );
        }
        assert_eq!(pose.trackers[0].pose.rotation, Quat::identity());
        assert_eq!(
            pose.trackers[1].pose.position,
            pose.joints[Joint::LeftAnkle.index()]
        );
    }
}

#[test]
fn projections_are_inside_both_resolutions_with_distortion() {
    let truth = Motion::Stand.sample(&Skeleton::default(), 0.0);
    for resolution in [Resolution::Hd720, Resolution::Hd1080] {
        let mut cameras = ring(32, 3.0, 1.2, 1.75, resolution).unwrap();
        for camera in &mut cameras {
            camera.model.intrinsics.distortion.k1 = -0.08;
            let mut observer = Observer::new(7);
            let packet = observer.observe(camera, &truth, 0);
            assert_eq!(packet.observation.joints.len(), Joint::ALL.len());
            for detection in &packet.observation.joints {
                let pixel = camera
                    .model
                    .project(&Point3::from(truth.joints[detection.joint.index()]))
                    .unwrap();
                assert!((pixel.x - detection.u as f64).abs() < 0.001);
                assert!((pixel.y - detection.v as f64).abs() < 0.001);
                assert!(
                    detection.u >= 0.0 && detection.u < packet.observation.image_size.width as f32
                );
                assert!(
                    detection.v >= 0.0 && detection.v < packet.observation.image_size.height as f32
                );
            }
        }
    }
}

#[test]
fn camera_basis_is_right_handed_and_image_v_points_down() {
    let camera = looking_at(
        Vec3::new(0.0, 1.0, -3.0),
        Vec3::new(0.0, 1.0, 0.0),
        Resolution::Hd720,
        Default::default(),
    )
    .unwrap();
    let center = camera.project(&Point3::new(0.0, 1.0, 0.0)).unwrap();
    let up = camera.project(&Point3::new(0.0, 1.1, 0.0)).unwrap();
    assert!(up.y < center.y);
    assert!(
        (camera
            .extrinsics
            .rotation
            .to_rotation_matrix()
            .matrix()
            .determinant()
            - 1.0)
            .abs()
            < 1e-12
    );
    assert!(camera.project(&Point3::new(0.0, 1.0, -4.0)).is_none());
}

#[test]
fn scripts_have_expected_contacts_positions_and_rotations() {
    let skeleton = Skeleton::default();
    let lift = Motion::FootLift {
        foot: Foot::Left,
        start_s: 1.0,
        rise_s: 0.5,
        hold_s: 2.0,
        lower_s: 0.5,
        height_m: 0.2,
    };
    let standing = Motion::Stand.sample(&skeleton, 0.0);
    let held = lift.sample(&skeleton, 2.0);
    assert_eq!(held.contact, [false, true]);
    assert!(
        (held.trackers[1].pose.position.y - standing.trackers[1].pose.position.y - 0.2).abs()
            < 1e-12
    );
    assert_eq!(
        held.trackers[1].pose,
        lift.sample(&skeleton, 3.0).trackers[1].pose
    );
    assert_eq!(lift.sample(&skeleton, 4.0).contact, [true; 2]);
    let jump = Motion::Jump {
        start_s: 1.0,
        duration_s: 1.0,
        height_m: 0.3,
    };
    assert_eq!(jump.sample(&skeleton, 1.5).contact, [false; 2]);
    assert_eq!(jump.sample(&skeleton, 2.0).contact, [true; 2]);
    assert!(
        (jump.sample(&skeleton, 1.5).trackers[0].pose.position.y
            - standing.trackers[0].pose.position.y
            - 0.3)
            .abs()
            < 1e-12
    );
    let turn = Motion::Turn {
        yaw_rad_s: std::f64::consts::FRAC_PI_2,
    };
    let turned = turn.sample(&skeleton, 1.0);
    let forward = turned.trackers[0].pose.rotation * Vec3::new(0.0, 0.0, -1.0);
    assert!((forward - Vec3::new(-1.0, 0.0, 0.0)).norm() < 1e-12);
    assert_eq!(turned.contact, [true; 2]);
    let crouch = Motion::Crouch {
        depth_m: 0.3,
        cycle_s: 2.0,
    };
    assert!(
        crouch.sample(&skeleton, 1.0).trackers[0].pose.position.y
            < standing.trackers[0].pose.position.y - 0.29
    );
    let kick = Motion::Kick {
        foot: Foot::Right,
        start_s: 0.0,
        duration_s: 1.0,
        reach_m: 0.4,
    };
    assert_eq!(kick.sample(&skeleton, 0.5).contact, [true, false]);
    assert!(kick.sample(&skeleton, 0.5).trackers[2].pose.position.z < -0.39);
    let step = Motion::Step {
        foot: Foot::Right,
        start_s: 1.0,
        duration_s: 1.0,
        distance_m: 0.3,
        lift_m: 0.1,
    };
    assert_eq!(
        step.sample(&skeleton, 0.0).trackers[0].pose,
        standing.trackers[0].pose
    );
    assert_eq!(step.sample(&skeleton, 1.5).contact, [true, false]);
    assert_eq!(step.sample(&skeleton, 2.0).contact, [true; 2]);
    assert!((step.sample(&skeleton, 2.0).trackers[2].pose.position.z + 0.3).abs() < 1e-12);
}

#[test]
fn walking_stance_does_not_slide_and_legs_preserve_length() {
    let skeleton = Skeleton::default();
    let motion = Motion::WalkPath {
        velocity_m_s: Vec3::new(0.2, 0.0, -0.2),
        cycle_s: 1.0,
        lift_m: 0.1,
    };
    motion.validate(&skeleton).unwrap();
    let a = motion.sample(&skeleton, 0.1);
    let b = motion.sample(&skeleton, 0.4);
    assert!(a.contact[0] && b.contact[0]);
    assert_eq!(a.trackers[1].pose.position, b.trackers[1].pose.position);
    assert!(
        motion.sample(&skeleton, 0.75).trackers[1].pose.position.y > skeleton.feet()[0].position.y
    );
    for i in 0..100 {
        let truth = motion.sample(&skeleton, i as f64 / 50.0);
        for [a, b] in [
            [Joint::LeftHip, Joint::LeftKnee],
            [Joint::LeftKnee, Joint::LeftAnkle],
            [Joint::RightHip, Joint::RightKnee],
            [Joint::RightKnee, Joint::RightAnkle],
        ] {
            assert!(
                ((truth.joints[a.index()] - truth.joints[b.index()]).norm()
                    - 0.255 * skeleton.height_m)
                    .abs()
                    < 1e-10
            );
        }
    }
    let in_place = Motion::WalkInPlace {
        cycle_s: 1.0,
        lift_m: 0.1,
    };
    assert_eq!(in_place.sample(&skeleton, 0.75).contact, [false, true]);
}

#[test]
fn dropout_and_occlusion_omit_joints_and_scores_stay_bounded() {
    let mut camera = fixture().cameras.remove(0);
    let truth = Motion::Stand.sample(&Skeleton::default(), 0.0);
    let mut observer = Observer::new(5);
    camera.stream.dropout[Joint::LeftAnkle.index()] = 1.0;
    camera.stream.score_min = 0.3;
    camera.stream.score_max = 0.4;
    let clear = observer.observe(&camera, &truth, 0);
    assert!(clear.observation.joint(Joint::LeftAnkle).is_none());
    assert!(
        clear
            .observation
            .joints
            .iter()
            .all(|j| (0.3..=0.4).contains(&j.score))
    );
    camera.stream.occlusion_radius_px = 200.0;
    let occluded = observer.observe(&camera, &truth, 1);
    assert!(occluded.observation.joints.len() < clear.observation.joints.len());
    camera.stream.dropout = [1.0; mocap_core::JOINT_COUNT];
    assert!(
        observer
            .observe(&camera, &truth, 2)
            .observation
            .joints
            .is_empty()
    );
}

#[test]
fn rotating_feet_clear_the_floor_and_zero_lift_is_grounded() {
    let skeleton = Skeleton::default();
    let motions = [
        Motion::WalkInPlace {
            cycle_s: 1.0,
            lift_m: 0.001,
        },
        Motion::Kick {
            foot: Foot::Right,
            start_s: 0.0,
            duration_s: 1.0,
            reach_m: 0.4,
        },
        Motion::Turn { yaw_rad_s: 1.0 },
    ];
    for motion in motions {
        for i in 0..101 {
            let truth = motion.sample(&skeleton, i as f64 / 100.0);
            for joint in [
                Joint::LeftHeel,
                Joint::RightHeel,
                Joint::LeftBigToe,
                Joint::RightBigToe,
                Joint::LeftSmallToe,
                Joint::RightSmallToe,
                Joint::LeftFootTip,
                Joint::RightFootTip,
            ] {
                assert!(truth.joints[joint.index()].y >= -1e-12);
            }
        }
    }
    assert_eq!(
        Motion::WalkInPlace {
            cycle_s: 1.0,
            lift_m: 0.0
        }
        .sample(&skeleton, 0.7)
        .contact,
        [true; 2]
    );
    assert_eq!(
        Motion::Kick {
            foot: Foot::Left,
            start_s: 0.0,
            duration_s: 1.0,
            reach_m: 0.0
        }
        .sample(&skeleton, 0.5)
        .contact,
        [true; 2]
    );
}

#[test]
fn camera_rates_offsets_clock_drift_and_latency_are_independent() {
    let mut description = ScenarioDescription::camera_ring(7, 2, 1.0).unwrap();
    description.vr = None;
    description.cameras[0].stream.fps = 10.0;
    description.cameras[1].stream.fps = 20.0;
    description.cameras[1].stream.frame_offset_s = 0.01;
    description.cameras[1].stream.clock = ClockConfig {
        offset_s: 2.0,
        drift_ppm: 250.0,
    };
    let packets = observations(&description);
    assert_eq!(
        packets
            .iter()
            .filter(|p| p.observation.camera == description.cameras[0].key)
            .count(),
        10
    );
    assert_eq!(
        packets
            .iter()
            .filter(|p| p.observation.camera == description.cameras[1].key)
            .count(),
        20
    );
    assert!(
        packets
            .iter()
            .filter(|p| p.observation.camera == description.cameras[1].key)
            .all(|p| p.exposure_time >= HostTime::from_secs_f64(0.01))
    );
    for packet in packets {
        assert!(packet.observation.received_at > packet.observation.frame_time);
        assert!(
            (packet.clock_mapping.to_host(packet.source_timestamp_ns).0 - packet.exposure_time.0)
                .abs()
                <= 1
        );
        assert_eq!(packet.observation.frame_time, packet.exposure_time);
    }
    let clock = ClockConfig {
        offset_s: -3.0,
        drift_ppm: -500.0,
    }
    .mapping(ClockId(1), HostTime(0), None);
    let time = HostTime::from_secs_f64(20.0);
    assert!((clock.to_host(clock.to_device(time)).0 - time.0).abs() <= 1);
}

#[test]
fn bad_calibration_changes_advertised_geometry_only() {
    let mut description = fixture();
    let baseline = observations(&description);
    fault(
        &mut description,
        FaultKind::BadCalibration {
            translation_m: [0.2, 0.0, 0.0],
            rotation_rad: [0.0, 0.1, 0.0],
        },
    );
    let broken = observations(&description);
    assert_eq!(at(&baseline, 0.5).observation, at(&broken, 0.5).observation);
    assert_ne!(at(&baseline, 0.5).calibration, at(&broken, 0.5).calibration);
    assert_eq!(at(&baseline, 0.8).calibration, at(&broken, 0.8).calibration);
}

#[test]
fn nonsynchronization_offsets_reported_time_but_preserves_true_clock() {
    let mut description = fixture();
    fault(
        &mut description,
        FaultKind::NonSynchronized { offset_s: -0.15 },
    );
    let packets = observations(&description);
    let broken = at(&packets, 0.5);
    assert_eq!(broken.observation.frame_time, HostTime::from_secs_f64(0.35));
    assert_eq!(
        broken.clock_mapping.to_host(broken.source_timestamp_ns),
        broken.exposure_time
    );
    assert_eq!(
        at(&packets, 0.8).observation.frame_time,
        HostTime::from_secs_f64(0.8)
    );
}

#[test]
fn reflection_and_joint_swap_produce_distinct_faults() {
    let mut description = fixture();
    description.motion = Motion::FootLift {
        foot: Foot::Left,
        start_s: 0.0,
        rise_s: 0.1,
        hold_s: 1.0,
        lower_s: 0.1,
        height_m: 0.2,
    };
    let baseline = observations(&description);
    fault(&mut description, FaultKind::MirrorPerson);
    let mirrored = observations(&description);
    let original = at(&baseline, 0.5)
        .observation
        .joint(Joint::LeftAnkle)
        .unwrap();
    let reflected = at(&mirrored, 0.5)
        .observation
        .joint(Joint::LeftAnkle)
        .unwrap();
    let center = description.cameras[0].model.intrinsics.cx as f32;
    assert!((original.u + reflected.u - 2.0 * center).abs() < 0.001);
    assert_eq!(original.v, reflected.v);
    description.faults[0].effect = FaultKind::SwapLeftRight;
    let swapped = observations(&description);
    let wrong_label = at(&swapped, 0.5)
        .observation
        .joint(Joint::RightAnkle)
        .unwrap();
    assert_eq!(original.u, wrong_label.u);
    assert_eq!(original.v, wrong_label.v);
    assert_ne!(
        at(&mirrored, 0.5).observation.joints,
        at(&swapped, 0.5).observation.joints
    );
}

#[test]
fn stopped_streams_resume_with_correct_epoch_and_session() {
    for (effect, epoch, session) in [
        (FaultKind::CameraStall, 1, 1),
        (FaultKind::Disconnect, 2, 2),
        (FaultKind::DeviceLock, 2, 1),
    ] {
        let mut description = fixture();
        fault(&mut description, effect);
        let events: Vec<_> = description.replay().unwrap().collect();
        let transitions: Vec<_> = events
            .iter()
            .filter_map(|e| match &e.kind {
                EventKind::Fault(f) => Some((e.at, f.phase)),
                _ => None,
            })
            .collect();
        assert_eq!(
            transitions,
            [
                (HostTime::from_secs_f64(0.25), FaultPhase::Started),
                (HostTime::from_secs_f64(0.75), FaultPhase::Ended)
            ]
        );
        let packets = observations(&description);
        assert!(
            packets
                .iter()
                .all(|p| p.exposure_time < HostTime::from_secs_f64(0.25)
                    || p.exposure_time >= HostTime::from_secs_f64(0.75))
        );
        assert_eq!(at(&packets, 0.2).observation.epoch.0, 1);
        assert_eq!(at(&packets, 0.8).observation.epoch.0, epoch);
        assert_eq!(at(&packets, 0.8).session.0, session);
    }
}

#[test]
fn clock_reset_changes_origin_and_clock_id_permanently() {
    let mut description = fixture();
    fault(&mut description, FaultKind::ClockReset);
    let packets = observations(&description);
    assert_eq!(at(&packets, 0.25).source_timestamp_ns, 0);
    assert_ne!(
        at(&packets, 0.2).clock_mapping.clock,
        at(&packets, 0.3).clock_mapping.clock
    );
    assert_eq!(at(&packets, 0.8).source_timestamp_ns, 550_000_000);
    assert_eq!(
        at(&packets, 0.3).clock_mapping.clock,
        at(&packets, 0.8).clock_mapping.clock
    );
}

#[test]
fn flood_increases_rate_only_during_its_interval() {
    let mut description = fixture();
    fault(&mut description, FaultKind::Flood { multiplier: 10 });
    let packets = observations(&description);
    let count = |start, end| {
        packets
            .iter()
            .filter(|p| {
                p.exposure_time >= HostTime::from_secs_f64(start)
                    && p.exposure_time < HostTime::from_secs_f64(end)
            })
            .count()
    };
    assert_eq!(count(0.0, 0.25), 5);
    assert_eq!(count(0.25, 0.75), 100);
    assert_eq!(count(0.75, 1.0), 5);
}

#[test]
fn raw_faults_never_contaminate_valid_observations() {
    for values in [InvalidValues::Nan, InvalidValues::OutOfRange] {
        let mut description = fixture();
        fault(&mut description, FaultKind::Invalid { values });
        let events: Vec<_> = description.replay().unwrap().collect();
        let raw: Vec<_> = events
            .iter()
            .filter_map(|e| match &e.kind {
                EventKind::RawObservation(frame) => Some(frame),
                _ => None,
            })
            .collect();
        assert_eq!(raw.len(), 10);
        for frame in raw {
            assert!(
                frame
                    .metadata
                    .observation
                    .joints
                    .iter()
                    .all(|j| j.u.is_finite() && j.score.is_finite())
            );
            match values {
                InvalidValues::Nan => assert!(frame.joints[0].u.is_nan()),
                InvalidValues::OutOfRange => {
                    assert!(frame.joints[0].u < 0.0);
                    assert_eq!(frame.joints[0].joint, u32::MAX);
                }
            }
        }
        assert_eq!(observations(&description).len(), 10);
    }
}

#[test]
fn flood_crosses_jittered_boundaries_without_repeated_captures() {
    let mut description = fixture();
    description.cameras[0].stream.frame_jitter_s = 0.001;
    description.cameras[0].stream.frame_offset_s = 0.01;
    fault(&mut description, FaultKind::Flood { multiplier: 10 });
    description.faults[0].start_s = 0.263;
    description.faults[0].end_s = 0.763;
    for seed in 0..10 {
        description.seed = seed;
        let mut packets = observations(&description);
        packets.sort_by_key(|p| p.observation.sequence);
        assert!(
            packets
                .windows(2)
                .all(|w| w[0].exposure_time < w[1].exposure_time)
        );
        assert!(packets.len() < 120);
        assert_eq!(
            at(&packets, 0.263).exposure_time,
            HostTime::from_secs_f64(0.263)
        );
        assert_eq!(
            at(&packets, 0.763).exposure_time,
            HostTime::from_secs_f64(0.763)
        );
        let count = packets
            .iter()
            .filter(|p| description.faults[0].active(p.exposure_time))
            .count();
        assert!((99..=102).contains(&count));
    }
}

#[test]
fn vr_offsets_noise_latency_and_latest_adapter() {
    let skeleton = Skeleton::default();
    let truth = Motion::Turn { yaw_rad_s: 0.5 }.sample(&skeleton, 1.0);
    let config = VrConfig::default();
    let mut generator = VrGenerator::new(1);
    let packets = generator.sample(&config, &truth);
    assert_eq!(
        packets[0].sample.pose.position,
        truth.joints[Joint::Nose.index()] + truth.trackers[0].pose.rotation * config.head_offset_m
    );
    assert_eq!(
        packets[1].sample.pose.position,
        truth.joints[Joint::LeftWrist.index()]
    );
    let mut source = VrReplaySource::default();
    assert!(source.latest(VrDevice::Head).is_none());
    for packet in packets {
        assert!(packet.sample.received_at > packet.capture_time);
        source.receive(packet.sample);
    }
    assert_eq!(source.latest(VrDevice::Head), Some(packets[0].sample));
    let mut old = packets[0].sample;
    old.received_at = HostTime(0);
    source.receive(old);
    assert_eq!(source.latest(VrDevice::Head), Some(packets[0].sample));
    let noisy = VrConfig {
        position_noise_std_m: 0.01,
        rotation_noise_std_rad: 0.01,
        ..config
    };
    assert_ne!(VrGenerator::new(1).sample(&noisy, &truth), packets);
    assert_eq!(
        VrGenerator::new(1).sample(&noisy, &truth),
        VrGenerator::new(1).sample(&noisy, &truth)
    );
}

#[test]
fn replay_is_ordered_with_jitter_inflight_frames_and_positive_bad_time() {
    let mut description = ScenarioDescription::camera_ring(8, 4, 1.0).unwrap();
    for camera in &mut description.cameras {
        camera.stream.frame_jitter_s = 0.002;
        camera.stream.delivery_latency_s = 0.3;
        camera.stream.delivery_jitter_s = 0.29;
    }
    description.vr.as_mut().unwrap().latency_jitter_s = 0.009;
    fault(
        &mut description,
        FaultKind::NonSynchronized { offset_s: 0.8 },
    );
    let events: Vec<_> = description.replay().unwrap().collect();
    assert!(events.windows(2).all(|w| w[0].at <= w[1].at));
    assert!(events.last().unwrap().at > HostTime::from_secs_f64(description.duration_s));
    for event in &events {
        if let EventKind::Observation(packet) = &event.kind {
            assert_eq!(event.at, packet.observation.received_at);
            assert!(packet.observation.received_at > packet.observation.frame_time);
        }
    }
    // Delivery reordering is allowed; exposure timestamps remain available for consumers.
    let packets = observations(&description);
    let camera = description.cameras[1].key;
    let sequences: Vec<_> = packets
        .iter()
        .filter(|p| p.observation.camera == camera)
        .map(|p| p.observation.sequence)
        .collect();
    assert!(sequences.windows(2).any(|w| w[0] > w[1]));
}

#[test]
fn json_description_roundtrips_and_replays_identically() {
    let mut description = fixture();
    fault(
        &mut description,
        FaultKind::Invalid {
            values: InvalidValues::Nan,
        },
    );
    let json = serde_json::to_string_pretty(&description).unwrap();
    assert!(!json.contains("NaN"));
    let restored: ScenarioDescription = serde_json::from_str(&json).unwrap();
    assert_eq!(description, restored);
    restored.validate().unwrap();
    assert_eq!(observations(&description), observations(&restored));
}

#[test]
fn invalid_configs_fail_before_iteration() {
    assert!(Skeleton::new(f64::NAN).is_err());
    assert!(ring(33, 3.0, 1.2, 1.75, Resolution::Hd720).is_err());
    assert!(
        looking_at(
            Vec3::zeros(),
            Vec3::zeros(),
            Resolution::Hd720,
            Default::default()
        )
        .is_err()
    );
    let mut description = fixture();
    description.cameras[0].stream.fps = 0.0;
    assert!(description.replay().is_err());
    description = fixture();
    description.cameras.push(description.cameras[0].clone());
    assert!(description.replay().is_err());
    description = fixture();
    description.cameras[0].model.extrinsics.rotation =
        Quat::new_unchecked(nalgebra::Quaternion::new(2.0, 0.0, 0.0, 0.0));
    assert!(description.replay().is_err());
    description = fixture();
    description.motion = Motion::FootLift {
        foot: Foot::Left,
        start_s: 0.0,
        rise_s: 0.0,
        hold_s: 1.0,
        lower_s: 0.5,
        height_m: 0.1,
    };
    assert!(description.replay().is_err());
    description = fixture();
    fault(&mut description, FaultKind::Flood { multiplier: 1000 });
    assert!(description.replay().is_err());
}

#[test]
fn generate_32_cameras_reports_time() {
    let description = ScenarioDescription::camera_ring(123, 32, 10.0).unwrap();
    let start = Instant::now();
    let mut observation_count = 0;
    let mut vr_count = 0;
    let mut last = HostTime(i64::MIN);
    for event in description.replay().unwrap() {
        assert!(event.at >= last);
        last = event.at;
        match event.kind {
            EventKind::Observation(_) => observation_count += 1,
            EventKind::Vr(_) => vr_count += 1,
            _ => {}
        }
    }
    let elapsed = start.elapsed();
    let profile = if cfg!(debug_assertions) {
        "debug"
    } else {
        "release"
    };
    println!(
        "32-camera synthetic replay: duration=10s, camera_fps=30, observations={observation_count}, vr_samples={vr_count}, elapsed_ms={:.3}, build={profile}",
        elapsed.as_secs_f64() * 1000.0
    );
    assert_eq!(observation_count, 9600);
    assert_eq!(vr_count, 2700);
    assert!(
        elapsed < Duration::from_secs(10),
        "generation exceeded simulated duration"
    );
}
