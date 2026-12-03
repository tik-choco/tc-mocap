use mocap_core::{HostTime, ImageSize, Joint};
use mocap_protocol::{limits::*, pb::envelope::Body, *};
use prost::Message;

fn image() -> ImageSize {
    ImageSize {
        width: 640,
        height: 480,
    }
}

fn pose() -> pb::Pose2DFrame {
    pb::Pose2DFrame {
        model_id: "example-model".into(),
        joint_schema_id: "body-v1".into(),
        model_revision: "1".into(),
        image_width: 640,
        image_height: 480,
        orientation: pb::Orientation::Orientation0 as i32,
        crop_to_image: Some(pb::Affine2D {
            a: 1.0,
            d: 1.0,
            ..Default::default()
        }),
        joints: vec![pb::JointObservation {
            joint: 11,
            u: 320.0,
            v: 240.0,
            score: 0.75,
            visibility: None,
        }],
        ..Default::default()
    }
}

#[test]
fn details_are_additive_bounded_unique_and_finite() {
    let mut frame = pose();
    let body = validate_pose2d_frame(&frame).unwrap().joints;
    frame.details = (0..51)
        .map(|joint| pb::JointObservation {
            joint,
            u: 100.0,
            v: 120.0,
            score: 0.8,
            visibility: None,
        })
        .collect();
    let result = validate_pose2d_frame(&frame).unwrap();
    assert_eq!(result.joints, body);
    assert_eq!(result.details.len(), 51);
    assert_eq!(result.details[50].point.index(), 50);
    let valid = frame.clone();
    frame.details.push(frame.details[0]);
    assert!(matches!(
        validate_pose2d_frame(&frame),
        Err(ProtocolError::TooMany("details"))
    ));
    frame = valid.clone();
    frame.details[0].joint = 51;
    assert!(matches!(
        validate_pose2d_frame(&frame),
        Err(ProtocolError::InvalidJoint)
    ));
    frame.details[0].joint = u32::MAX;
    assert!(validate_pose2d_frame(&frame).is_err());
    frame = valid.clone();
    frame.details[1].joint = 0;
    assert!(matches!(
        validate_pose2d_frame(&frame),
        Err(ProtocolError::DuplicateJoint)
    ));
    for (u, v, score) in [
        (f32::NAN, 0.0, 0.8),
        (0.0, f32::INFINITY, 0.8),
        (10000.0, 0.0, 0.8),
        (0.0, -10000.0, 0.8),
        (0.0, 0.0, f32::NAN),
        (0.0, 0.0, -0.00001),
        (0.0, 0.0, 1.00001),
    ] {
        frame = valid.clone();
        frame.details[0].u = u;
        frame.details[0].v = v;
        frame.details[0].score = score;
        assert!(validate_pose2d_frame(&frame).is_err());
    }
    frame = valid;
    frame.details[0].u = -640.0 * COORDINATE_MARGIN;
    frame.details[0].v = 480.0 * (1.0 + COORDINATE_MARGIN);
    assert!(validate_pose2d_frame(&frame).is_ok());
}

fn envelope(body: Body) -> pb::Envelope {
    pb::Envelope {
        protocol_version: PROTOCOL_VERSION,
        body: Some(body),
    }
}

#[test]
fn envelope_rejection_paths_and_exact_byte_boundary() {
    assert_eq!(
        decode_envelope(&vec![0; MAX_MESSAGE_BYTES + 1]),
        Err(ProtocolError::TooLarge)
    );
    assert_eq!(decode_envelope(&[0xff]), Err(ProtocolError::Decode));
    for version in [0, PROTOCOL_VERSION + 1, u32::MAX] {
        let mut e = envelope(Body::Goodbye(pb::Goodbye::default()));
        e.protocol_version = version;
        assert_eq!(
            decode_envelope(&e.encode_to_vec()),
            Err(ProtocolError::Version)
        );
        assert_eq!(encode_envelope(&e), Err(ProtocolError::Version));
        assert_eq!(validate_envelope(&e, None), Err(ProtocolError::Version));
    }
    let missing = pb::Envelope {
        protocol_version: PROTOCOL_VERSION,
        body: None,
    };
    assert_eq!(
        decode_envelope(&missing.encode_to_vec()),
        Err(ProtocolError::MissingBody)
    );
    assert_eq!(encode_envelope(&missing), Err(ProtocolError::MissingBody));
    assert_eq!(
        validate_envelope(&missing, None),
        Err(ProtocolError::MissingBody)
    );
    // The encoder limits wire size; body validators enforce semantic string limits.
    let exact = envelope(Body::Goodbye(pb::Goodbye {
        reason: "x".repeat(MAX_MESSAGE_BYTES - 11),
    }));
    assert_eq!(exact.encoded_len(), MAX_MESSAGE_BYTES);
    let encoded = encode_envelope(&exact).expect("exact byte cap");
    assert_eq!(decode_envelope(&encoded).expect("decode exact cap"), exact);
    let over = envelope(Body::Goodbye(pb::Goodbye {
        reason: "x".repeat(MAX_MESSAGE_BYTES),
    }));
    assert_eq!(encode_envelope(&over), Err(ProtocolError::TooLarge));
}

#[test]
fn additive_unknown_fields_are_skipped_and_unknown_body_is_rejected() {
    let e = envelope(Body::Goodbye(pb::Goodbye {
        reason: "stopped".into(),
    }));
    let mut bytes = encode_envelope(&e).expect("fixture envelope");
    // Unknown varint field 99 = 7 is an additive schema extension.
    bytes.extend_from_slice(&[0x98, 0x06, 0x07]);
    let decoded = decode_envelope(&bytes).expect("unknown field skipped");
    assert_eq!(decoded, e);
    assert_ne!(encode_envelope(&decoded).expect("re-encode"), bytes);
    // Version 1 and unknown length-delimited body field 30, empty payload.
    assert_eq!(
        decode_envelope(&[0x08, 0x01, 0xF2, 0x01, 0x00]),
        Err(ProtocolError::MissingBody)
    );
}

#[test]
fn all_pose_numeric_fields_reject_nonfinite_values() {
    for invalid in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY] {
        for field in 0..11 {
            let mut p = pose();
            let crop = p.crop_to_image.as_mut().expect("fixture affine");
            let name = match field {
                0 => {
                    p.joints[0].u = invalid;
                    "u"
                }
                1 => {
                    p.joints[0].v = invalid;
                    "v"
                }
                2 => {
                    p.joints[0].score = invalid;
                    "score"
                }
                3 => {
                    p.joints[0].visibility = Some(invalid);
                    "visibility"
                }
                4 => {
                    p.blur = Some(invalid);
                    "blur"
                }
                5 => {
                    crop.a = invalid;
                    "crop_to_image"
                }
                6 => {
                    crop.b = invalid;
                    "crop_to_image"
                }
                7 => {
                    crop.tx = invalid;
                    "crop_to_image"
                }
                8 => {
                    crop.c = invalid;
                    "crop_to_image"
                }
                9 => {
                    crop.d = invalid;
                    "crop_to_image"
                }
                _ => {
                    crop.ty = invalid;
                    "crop_to_image"
                }
            };
            assert_eq!(
                validate_pose2d_frame(&p),
                Err(ProtocolError::NonFinite(name))
            );
        }
    }
}

#[test]
fn joints_scores_coordinates_and_absence() {
    for id in [25, 65_536, u32::MAX] {
        let mut p = pose();
        p.joints[0].joint = id;
        assert_eq!(validate_pose2d_frame(&p), Err(ProtocolError::InvalidJoint));
    }
    let mut p = pose();
    p.joints.push(p.joints[0]);
    assert_eq!(
        validate_pose2d_frame(&p),
        Err(ProtocolError::DuplicateJoint)
    );
    p.joints = vec![p.joints[0]; MAX_JOINTS + 1];
    assert_eq!(
        validate_pose2d_frame(&p),
        Err(ProtocolError::TooMany("joints"))
    );
    for field in ["score", "visibility"] {
        for value in [-0.001, 1.001] {
            let mut p = pose();
            if field == "score" {
                p.joints[0].score = value;
            } else {
                p.joints[0].visibility = Some(value);
            }
            assert_eq!(
                validate_pose2d_frame(&p),
                Err(ProtocolError::OutOfRange(field))
            );
        }
    }
    for (u, v, field) in [
        (-321.0, 0.0, "u"),
        (961.0, 0.0, "u"),
        (0.0, -241.0, "v"),
        (0.0, 721.0, "v"),
    ] {
        let mut p = pose();
        p.joints[0].u = u;
        p.joints[0].v = v;
        assert_eq!(
            validate_pose2d_frame(&p),
            Err(ProtocolError::OutOfRange(field))
        );
    }
    let mut p = pose();
    p.joints[0].score = -SCORE_EPSILON;
    p.joints[0].visibility = Some(1.0 + SCORE_EPSILON);
    p.joints[0].u = -320.0;
    p.joints[0].v = 720.0;
    let checked = validate_pose2d_frame(&p).expect("epsilon and margin boundaries");
    assert_eq!(checked.joints[0].score, 0.0);
    assert_eq!(checked.joints[0].visibility, Some(1.0));
    assert_eq!(checked.joints[0].joint, Joint::LeftHip);
    assert_eq!(checked.joints.len(), 1);
    p.joints.clear();
    assert!(
        validate_pose2d_frame(&p)
            .expect("missing joints")
            .joints
            .is_empty()
    );
    p.joints = Joint::ALL
        .iter()
        .map(|j| pb::JointObservation {
            joint: *j as u32,
            score: 1.0,
            ..Default::default()
        })
        .collect();
    assert_eq!(
        validate_pose2d_frame(&p)
            .expect("all core ids")
            .joints
            .len(),
        mocap_core::JOINT_COUNT
    );
}

#[test]
fn pose_dimensions_identifiers_required_fields_and_enums() {
    for dimension in [
        0,
        MIN_IMAGE_DIMENSION - 1,
        MAX_IMAGE_DIMENSION + 1,
        u32::MAX,
    ] {
        for width in [true, false] {
            let mut p = pose();
            if width {
                p.image_width = dimension;
            } else {
                p.image_height = dimension;
            }
            assert_eq!(
                validate_pose2d_frame(&p),
                Err(ProtocolError::OutOfRange("image_size"))
            );
        }
    }
    validate_image_size(ImageSize {
        width: 16,
        height: 8192,
    })
    .expect("dimension boundaries");
    for field in ["model_id", "joint_schema_id", "model_revision"] {
        for long in [false, true] {
            let mut p = pose();
            let text = if long {
                "x".repeat(MAX_MODEL_ID_BYTES + 1)
            } else {
                String::new()
            };
            match field {
                "model_id" => p.model_id = text,
                "joint_schema_id" => p.joint_schema_id = text,
                _ => p.model_revision = text,
            }
            let error = if long {
                ProtocolError::StringTooLong(field)
            } else {
                ProtocolError::MissingField(field)
            };
            assert_eq!(validate_pose2d_frame(&p), Err(error));
        }
    }
    let mut p = pose();
    p.crop_to_image = None;
    assert_eq!(
        validate_pose2d_frame(&p),
        Err(ProtocolError::MissingField("crop_to_image"))
    );
    for value in [-1, 100] {
        let mut p = pose();
        p.orientation = value;
        assert_eq!(
            validate_pose2d_frame(&p),
            Err(ProtocolError::InvalidEnum("orientation"))
        );
        p = pose();
        p.timestamp_kind = value;
        assert_eq!(
            validate_pose2d_frame(&p),
            Err(ProtocolError::InvalidEnum("timestamp_kind"))
        );
    }
    let mut p = pose();
    p.orientation = 0;
    assert_eq!(
        validate_pose2d_frame(&p),
        Err(ProtocolError::OutOfRange("orientation"))
    );
    p = pose();
    p.blur = Some(-1.0);
    assert_eq!(
        validate_pose2d_frame(&p),
        Err(ProtocolError::OutOfRange("blur"))
    );
    for kind in 0..=5 {
        p = pose();
        p.timestamp_kind = kind;
        assert_eq!(
            validate_pose2d_frame(&p)
                .expect("known timestamp kind")
                .timestamp_kind as i32,
            kind
        );
    }
}

#[test]
fn hello_and_capability_rejections() {
    let hello = pb::Hello {
        min_protocol_version: 1,
        max_protocol_version: 2,
        mode: 1,
        ..Default::default()
    };
    validate_hello(&hello).expect("compatible range");
    for (min, max) in [(0, 1), (2, 1), (2, 3), (1, 0)] {
        let mut h = hello.clone();
        h.min_protocol_version = min;
        h.max_protocol_version = max;
        assert_eq!(validate_hello(&h), Err(ProtocolError::Version));
    }
    let mut h = hello.clone();
    h.mode = 99;
    assert_eq!(validate_hello(&h), Err(ProtocolError::InvalidEnum("mode")));
    h.mode = 0;
    assert_eq!(validate_hello(&h), Err(ProtocolError::OutOfRange("mode")));
    h = hello;
    h.app_version = "x".repeat(MAX_APP_VERSION_BYTES + 1);
    assert_eq!(
        validate_hello(&h),
        Err(ProtocolError::StringTooLong("app_version"))
    );
    let mut c = pb::Capabilities {
        max_cameras: 1,
        ..Default::default()
    };
    for count in [0, MAX_CAMERAS as u32 + 1] {
        c.max_cameras = count;
        assert_eq!(
            validate_capabilities(&c),
            Err(ProtocolError::OutOfRange("max_cameras"))
        );
    }
    c.max_cameras = 1;
    c.model_ids = vec!["x".into(); MAX_MODEL_IDS + 1];
    assert_eq!(
        validate_capabilities(&c),
        Err(ProtocolError::TooMany("model_ids"))
    );
    c.model_ids = vec!["x".repeat(MAX_MODEL_ID_BYTES + 1)];
    assert_eq!(
        validate_capabilities(&c),
        Err(ProtocolError::StringTooLong("model_id"))
    );
    c.model_ids = vec![String::new()];
    assert_eq!(
        validate_capabilities(&c),
        Err(ProtocolError::MissingField("model_id"))
    );
    c.model_ids = vec!["x".repeat(MAX_MODEL_ID_BYTES); MAX_MODEL_IDS];
    c.max_cameras = MAX_CAMERAS as u32;
    validate_capabilities(&c).expect("capability boundaries");
}

#[test]
fn descriptors_health_goodbye_and_roundtrip_rejections() {
    let descriptor = pb::CameraDescriptor {
        width: 640,
        height: 480,
        fps: 60.0,
        orientation: 1,
        ..Default::default()
    };
    for fps in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -1.0, 0.0] {
        let mut d = descriptor.clone();
        d.fps = fps;
        assert!(validate_camera_descriptor(&d).is_err());
    }
    let mut d = descriptor.clone();
    d.width = 0;
    assert_eq!(
        validate_camera_descriptor(&d),
        Err(ProtocolError::OutOfRange("image_size"))
    );
    d = descriptor.clone();
    d.orientation = 99;
    assert_eq!(
        validate_camera_descriptor(&d),
        Err(ProtocolError::InvalidEnum("orientation"))
    );
    d.orientation = 0;
    assert_eq!(
        validate_camera_descriptor(&d),
        Err(ProtocolError::OutOfRange("orientation"))
    );
    d = descriptor.clone();
    d.facing = "unknown".into();
    assert_eq!(
        validate_camera_descriptor(&d),
        Err(ProtocolError::OutOfRange("facing"))
    );
    d.facing = "x".repeat(MAX_MODEL_ID_BYTES + 1);
    assert_eq!(
        validate_camera_descriptor(&d),
        Err(ProtocolError::StringTooLong("facing"))
    );
    for facing in ["", "environment", "user", "external"] {
        d = descriptor.clone();
        d.facing = facing.into();
        validate_camera_descriptor(&d).expect("known facing");
    }
    for invalid in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -1.0] {
        for field in ["capture_fps", "inference_fps", "battery_level"] {
            let mut h = pb::Health::default();
            match field {
                "capture_fps" => h.capture_fps = invalid,
                "inference_fps" => h.inference_fps = invalid,
                _ => h.battery_level = Some(invalid),
            }
            assert!(validate_health(&h).is_err());
        }
    }
    assert_eq!(
        validate_health(&pb::Health {
            battery_level: Some(1.1),
            ..Default::default()
        }),
        Err(ProtocolError::OutOfRange("battery_level"))
    );
    let h = validate_health(&pb::Health {
        battery_level: Some(1.0 + SCORE_EPSILON),
        ..Default::default()
    })
    .expect("battery tolerance");
    assert_eq!(h.as_pb().battery_level, Some(1.0));
    assert_eq!(
        validate_goodbye(&pb::Goodbye {
            reason: "x".repeat(MAX_REASON_BYTES + 1)
        }),
        Err(ProtocolError::StringTooLong("reason"))
    );
    validate_goodbye(&pb::Goodbye {
        reason: "é".repeat(MAX_REASON_BYTES / 2),
    })
    .expect("UTF-8 byte boundary");
    assert_eq!(
        validate_goodbye(&pb::Goodbye {
            reason: "é".repeat(MAX_REASON_BYTES / 2 + 1)
        }),
        Err(ProtocolError::StringTooLong("reason"))
    );
    assert_eq!(
        validate_time_sync(&pb::TimeSync {
            device_receive_ns: 1,
            device_send_ns: 0,
            ..Default::default()
        }),
        Err(ProtocolError::TimeBackwards)
    );
}

#[test]
fn calibration_rejection_paths() {
    let board = pb::CalibrationObservation {
        board_id: "example-board".into(),
        corners: vec![pb::BoardCorner {
            id: 1,
            u: 32.0,
            v: 48.0,
        }],
        ..Default::default()
    };
    assert_eq!(
        validate_envelope(&envelope(Body::CalibrationObservation(board.clone())), None),
        Err(ProtocolError::MissingField("calibration_image_size"))
    );
    assert_eq!(
        validate_calibration_observation(
            &board,
            ImageSize {
                width: 0,
                height: 480
            }
        ),
        Err(ProtocolError::OutOfRange("image_size"))
    );
    let mut b = board.clone();
    b.board_id.clear();
    assert_eq!(
        validate_calibration_observation(&b, image()),
        Err(ProtocolError::MissingField("board_id"))
    );
    b.board_id = "x".repeat(MAX_MODEL_ID_BYTES + 1);
    assert_eq!(
        validate_calibration_observation(&b, image()),
        Err(ProtocolError::StringTooLong("board_id"))
    );
    b = board.clone();
    b.corners = vec![b.corners[0]; MAX_BOARD_CORNERS + 1];
    assert_eq!(
        validate_calibration_observation(&b, image()),
        Err(ProtocolError::TooMany("corners"))
    );
    b = board.clone();
    b.corners.push(b.corners[0]);
    assert_eq!(
        validate_calibration_observation(&b, image()),
        Err(ProtocolError::DuplicateCorner)
    );
    for field in ["u", "v"] {
        for value in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, -5000.0, 9000.0] {
            b = board.clone();
            if field == "u" {
                b.corners[0].u = value;
            } else {
                b.corners[0].v = value;
            }
            let error = if value.is_finite() {
                ProtocolError::OutOfRange(field)
            } else {
                ProtocolError::NonFinite(field)
            };
            assert_eq!(validate_calibration_observation(&b, image()), Err(error));
        }
    }
    b.corners = (0..MAX_BOARD_CORNERS as u32)
        .map(|id| pb::BoardCorner { id, u: 1.0, v: 1.0 })
        .collect();
    validate_calibration_observation(&b, image()).expect("corner cap");
}

#[test]
fn sequence_guard_epoch_reorder_overflow_and_capacity() {
    let mut g = SequenceGuard::default();
    assert_eq!(g.check(0, 1, 10), Ok(SequenceDecision::First));
    for seq in [10, 9] {
        assert_eq!(g.check(0, 1, seq), Err(ProtocolError::StaleSequence));
    }
    assert_eq!(g.check(0, 1, 11), Ok(SequenceDecision::Advanced));
    assert_eq!(g.check(1, 1, 0), Ok(SequenceDecision::First));
    assert_eq!(
        g.check(0, 2, 0),
        Ok(SequenceDecision::EpochChanged { previous_epoch: 1 })
    );
    assert_eq!(g.check(0, 1, 100), Err(ProtocolError::StaleEpoch));
    assert_eq!(g.check(0, 2, 1), Ok(SequenceDecision::Advanced));
    assert_eq!(
        g.check(0, u32::MAX, u64::MAX),
        Ok(SequenceDecision::EpochChanged { previous_epoch: 2 })
    );
    assert_eq!(g.check(0, u32::MAX, 0), Err(ProtocolError::StaleSequence));
    assert_eq!(g.check(0, 0, 0), Err(ProtocolError::StaleEpoch));
    g.reset();
    for camera in 0..MAX_CAMERAS as u32 {
        g.check(camera, 0, 0).expect("bounded camera");
    }
    assert_eq!(
        g.check(MAX_CAMERAS as u32, 0, 0),
        Err(ProtocolError::StreamLimit)
    );
    assert_eq!(g.check(0, 0, 1), Ok(SequenceDecision::Advanced));
}

#[test]
fn token_bucket_refill_flood_clock_rejection_and_per_stream_isolation() {
    assert!(matches!(
        RateGuard::new(0, 1),
        Err(ProtocolError::GuardConfig)
    ));
    assert!(matches!(
        RateGuard::new(1, 0),
        Err(ProtocolError::GuardConfig)
    ));
    let mut g = RateGuard::default();
    for _ in 0..DEFAULT_BURST {
        g.check(HostTime(0)).expect("burst");
    }
    assert_eq!(g.check(HostTime(0)), Err(ProtocolError::RateLimited));
    assert_eq!(g.check(HostTime(-1)), Err(ProtocolError::TimeBackwards));
    assert_eq!(
        g.check(HostTime(1_000_000)),
        Err(ProtocolError::RateLimited)
    );
    g.check(HostTime(10_000_000))
        .expect("fractional refill accumulates");
    assert_eq!(
        g.check(HostTime(10_000_000)),
        Err(ProtocolError::RateLimited)
    );
    let mut other = RateGuard::default();
    other.check(HostTime(0)).expect("independent stream");
    g.check(HostTime(i64::MAX)).expect("huge positive advance");
    for _ in 1..DEFAULT_BURST {
        g.check(HostTime(i64::MAX)).expect("refill capped to burst");
    }
    assert_eq!(g.check(HostTime(i64::MAX)), Err(ProtocolError::RateLimited));
    let mut extreme = RateGuard::new(1, 1).expect("config");
    extreme.check(HostTime(i64::MIN)).expect("first arrival");
    extreme
        .check(HostTime(i64::MAX))
        .expect("no subtract overflow");
    let mut sustained = RateGuard::new(120, 1).expect("config");
    for tick in 0..240 {
        sustained
            .check(HostTime(tick * 10_000_000))
            .expect("100 messages/s");
    }
}

#[test]
fn time_guard_backwards_forward_boundary_recovery_and_extremes() {
    for config in [0, -1] {
        assert!(matches!(
            TimeJumpGuard::new(config),
            Err(ProtocolError::GuardConfig)
        ));
    }
    let mut g = TimeJumpGuard::new(10).expect("config");
    g.check(-100).expect("negative source origin");
    g.check(-100).expect("equal timestamp allowed");
    assert_eq!(g.check(-101), Err(ProtocolError::TimeBackwards));
    assert_eq!(g.check(-89), Err(ProtocolError::TimeJump));
    g.check(-90)
        .expect("rejection preserves previous and boundary accepted");
    g.reset();
    g.check(i64::MIN).expect("new timeline");
    assert_eq!(g.check(i64::MAX), Err(ProtocolError::TimeJump));
    g.reset();
    g.check(i64::MAX).expect("new timeline");
    assert_eq!(g.check(i64::MIN), Err(ProtocolError::TimeBackwards));
    let mut default = TimeJumpGuard::default();
    default.check(0).expect("first");
    default
        .check(DEFAULT_MAX_TIME_JUMP_NS)
        .expect("default boundary");
    assert_eq!(
        default.check(2 * DEFAULT_MAX_TIME_JUMP_NS + 1),
        Err(ProtocolError::TimeJump)
    );
}
