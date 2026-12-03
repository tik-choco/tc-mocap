use mocap_core::ImageSize;
use mocap_protocol::{PROTOCOL_VERSION, decode_envelope, encode_envelope, pb, validate_envelope};
use pb::envelope::Body;
use std::{fs, path::Path};

fn fixtures() -> Vec<(&'static str, Body, &'static str)> {
    let pose = pb::Pose2DFrame {
        details: Vec::new(),
        session_id: 9_007_199_254_740_995,
        camera_index: 2,
        camera_epoch: 7,
        sequence: 9_007_199_254_740_997,
        model_id: "example-model".into(),
        joint_schema_id: "body-v1".into(),
        model_revision: "r1".into(),
        person_track_id: 3,
        source_clock_id: 9_007_199_254_740_999,
        frame_timestamp_ns: -9_007_199_254_740_993,
        timestamp_kind: pb::TimestampKind::MediaTimeline as i32,
        timestamp_uncertainty_us: 2500,
        inference_end_ns: -9_007_199_254_740_991,
        image_width: 640,
        image_height: 480,
        orientation: pb::Orientation::Orientation90 as i32,
        crop_to_image: Some(pb::Affine2D {
            a: 2.0,
            b: 0.25,
            tx: 16.0,
            c: -0.5,
            d: 2.0,
            ty: 8.0,
        }),
        intrinsics_revision: 4,
        joints: vec![
            pb::JointObservation {
                joint: 0,
                u: 0.0,
                v: 32.0,
                score: 0.5,
                visibility: Some(0.75),
            },
            pb::JointObservation {
                joint: 11,
                u: 320.0,
                v: 240.0,
                score: 1.0,
                visibility: None,
            },
        ],
        blur: Some(0.25),
        inference_us: 8000,
        dropped_frames: 2,
    };
    let mut absent = pose.clone();
    absent.blur = None;
    absent.joints[0].visibility = None;
    absent.frame_timestamp_ns = 9_007_199_254_740_993;
    absent.inference_end_ns = 9_007_199_254_740_995;
    vec![
        (
            "hello",
            Body::Hello(pb::Hello {
                min_protocol_version: 1,
                max_protocol_version: 2,
                device_id: 18_446_744_073_709_551_615,
                session_id: 9_007_199_254_740_995,
                mode: pb::ProcessingMode::KeypointsOnly as i32,
                app_version: "0.1.0".into(),
            }),
            r#"{
  "protocol_version": 1,
  "hello": {
    "min_protocol_version": 1, "max_protocol_version": 2,
    "device_id": "18446744073709551615", "session_id": "9007199254740995",
    "mode": 1, "app_version": "0.1.0"
  }
}"#,
        ),
        (
            "capabilities",
            Body::Capabilities(pb::Capabilities {
                model_ids: vec!["example-model".into(), "example-model-small".into()],
                webgpu: true,
                offscreen_canvas: false,
                request_video_frame_callback: true,
                capture_time_available: false,
                max_cameras: 2,
            }),
            r#"{
  "protocol_version": 1,
  "capabilities": {
    "model_ids": ["example-model", "example-model-small"],
    "webgpu": true, "offscreen_canvas": false, "request_video_frame_callback": true,
    "capture_time_available": false, "max_cameras": 2
  }
}"#,
        ),
        (
            "time_sync",
            Body::TimeSync(pb::TimeSync {
                round_id: 42,
                device_clock_id: 9_007_199_254_740_999,
                host_send_ns: 9_007_199_254_740_993,
                device_receive_ns: -1_234_567,
                device_send_ns: -1_234_000,
            }),
            r#"{
  "protocol_version": 1,
  "time_sync": {
    "round_id": 42, "device_clock_id": "9007199254740999",
    "host_send_ns": "9007199254740993",
    "device_receive_ns": "-1234567", "device_send_ns": "-1234000"
  }
}"#,
        ),
        (
            "camera_descriptor",
            Body::CameraDescriptor(pb::CameraDescriptor {
                camera_index: 2,
                camera_epoch: 7,
                width: 640,
                height: 480,
                fps: 59.5,
                orientation: pb::Orientation::Orientation270 as i32,
                preview_mirrored: true,
                facing: "external".into(),
                exposure_locked: true,
                focus_locked: false,
                white_balance_locked: true,
                intrinsics_revision: 4,
            }),
            r#"{
  "protocol_version": 1,
  "camera_descriptor": {
    "camera_index": 2, "camera_epoch": 7, "width": 640, "height": 480,
    "fps": 59.5, "orientation": 4, "preview_mirrored": true, "facing": "external",
    "exposure_locked": true, "focus_locked": false, "white_balance_locked": true,
    "intrinsics_revision": 4
  }
}"#,
        ),
        (
            "calibration_observation",
            Body::CalibrationObservation(pb::CalibrationObservation {
                camera_index: 2,
                camera_epoch: 7,
                sequence: 9_007_199_254_740_997,
                source_clock_id: 9_007_199_254_740_999,
                frame_timestamp_ns: 9_007_199_254_740_993,
                board_id: "example-board".into(),
                corners: vec![
                    pb::BoardCorner {
                        id: 0,
                        u: 16.5,
                        v: 32.25,
                    },
                    pb::BoardCorner {
                        id: 511,
                        u: 600.0,
                        v: 440.0,
                    },
                ],
            }),
            r#"{
  "protocol_version": 1,
  "calibration_observation": {
    "camera_index": 2, "camera_epoch": 7, "sequence": "9007199254740997",
    "source_clock_id": "9007199254740999", "frame_timestamp_ns": "9007199254740993",
    "board_id": "example-board",
    "corners": [{"id": 0, "u": 16.5, "v": 32.25}, {"id": 511, "u": 600.0, "v": 440.0}]
  }
}"#,
        ),
        (
            "pose2d_frame",
            Body::Pose2dFrame(pose),
            r#"{
  "protocol_version": 1,
  "pose2d_frame": {
    "session_id": "9007199254740995", "camera_index": 2, "camera_epoch": 7,
    "sequence": "9007199254740997", "model_id": "example-model",
    "joint_schema_id": "body-v1", "model_revision": "r1", "person_track_id": 3,
    "source_clock_id": "9007199254740999", "frame_timestamp_ns": "-9007199254740993",
    "timestamp_kind": 3, "timestamp_uncertainty_us": 2500,
    "inference_end_ns": "-9007199254740991", "image_width": 640, "image_height": 480,
    "orientation": 2, "crop_to_image": {"a": 2.0, "b": 0.25, "tx": 16.0, "c": -0.5, "d": 2.0, "ty": 8.0},
    "intrinsics_revision": 4,
    "joints": [{"joint": 0, "u": 0.0, "v": 32.0, "score": 0.5, "visibility": 0.75},
               {"joint": 11, "u": 320.0, "v": 240.0, "score": 1.0, "visibility": null}],
    "blur": 0.25, "inference_us": 8000, "dropped_frames": 2
  }
}"#,
        ),
        (
            "pose2d_frame_optional_absent",
            Body::Pose2dFrame(absent),
            r#"{
  "protocol_version": 1,
  "pose2d_frame": {
    "session_id": "9007199254740995", "camera_index": 2, "camera_epoch": 7,
    "sequence": "9007199254740997", "model_id": "example-model",
    "joint_schema_id": "body-v1", "model_revision": "r1", "person_track_id": 3,
    "source_clock_id": "9007199254740999", "frame_timestamp_ns": "9007199254740993",
    "timestamp_kind": 3, "timestamp_uncertainty_us": 2500,
    "inference_end_ns": "9007199254740995", "image_width": 640, "image_height": 480,
    "orientation": 2, "crop_to_image": {"a": 2.0, "b": 0.25, "tx": 16.0, "c": -0.5, "d": 2.0, "ty": 8.0},
    "intrinsics_revision": 4,
    "joints": [{"joint": 0, "u": 0.0, "v": 32.0, "score": 0.5, "visibility": null},
               {"joint": 11, "u": 320.0, "v": 240.0, "score": 1.0, "visibility": null}],
    "blur": null, "inference_us": 8000, "dropped_frames": 2
  }
}"#,
        ),
        (
            "health",
            Body::Health(pb::Health {
                capture_fps: 60.0,
                inference_fps: 29.5,
                queue_depth: 1,
                battery_level: Some(0.75),
                thermal_throttled: Some(false),
                page_visible: true,
                track_live: true,
            }),
            r#"{
  "protocol_version": 1,
  "health": {
    "capture_fps": 60.0, "inference_fps": 29.5, "queue_depth": 1,
    "battery_level": 0.75, "thermal_throttled": false, "page_visible": true, "track_live": true
  }
}"#,
        ),
        (
            "health_optional_absent",
            Body::Health(pb::Health::default()),
            r#"{
  "protocol_version": 1,
  "health": {
    "capture_fps": 0.0, "inference_fps": 0.0, "queue_depth": 0,
    "battery_level": null, "thermal_throttled": null, "page_visible": false, "track_live": false
  }
}"#,
        ),
        (
            "goodbye",
            Body::Goodbye(pb::Goodbye {
                reason: "capture stopped".into(),
            }),
            r#"{
  "protocol_version": 1,
  "goodbye": {"reason": "capture stopped"}
}"#,
        ),
    ]
}

#[test]
fn golden_envelopes() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("golden");
    let update = std::env::var("UPDATE_GOLDEN").as_deref() == Ok("1");
    if update {
        fs::create_dir_all(&root).expect("create golden directory");
    }
    for (name, body, description) in fixtures() {
        let envelope = pb::Envelope {
            protocol_version: PROTOCOL_VERSION,
            body: Some(body),
        };
        let bytes = encode_envelope(&envelope).expect("encode representative envelope");
        let expected_json = format!("{description}\n");
        let bin_path = root.join(format!("{name}.bin"));
        let json_path = root.join(format!("{name}.json"));
        if update {
            fs::write(&bin_path, &bytes).expect("update golden bytes");
            fs::write(&json_path, &expected_json).expect("update golden description");
        }
        let golden = fs::read(bin_path).expect("golden missing: run with UPDATE_GOLDEN=1");
        assert_eq!(bytes, golden, "wire bytes changed for {name}");
        assert_eq!(
            fs::read_to_string(json_path).expect("read golden description"),
            expected_json,
            "description changed for {name}"
        );
        let decoded = decode_envelope(&golden).expect("decode golden envelope");
        assert_eq!(decoded, envelope, "decoded fields changed for {name}");
        validate_envelope(
            &decoded,
            Some(ImageSize {
                width: 640,
                height: 480,
            }),
        )
        .expect("typed golden validation");
    }
}
