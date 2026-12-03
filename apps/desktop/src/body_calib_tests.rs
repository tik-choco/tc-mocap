//! Synthetic state and binding checks; no hardware or measured calibration.
use super::*;
use mocap_calibration::{
    body_anchored::{BodyPixelResiduals, BodyWorldConfidence},
    profile::{BodyAnchoredMetadata, CalibrationMethod},
    vr_anchored::CalibrationConfidence,
};

fn setup(count: usize) -> Engine {
    let cameras = crate::demo::cameras().unwrap();
    let config = Config {
        auto_download_models: false,
        data_dir: std::env::temp_dir().join(format!(
            "mocap-body-bindings-{}-{}",
            std::process::id(),
            std::time::SystemTime::now()
                .duration_since(std::time::UNIX_EPOCH)
                .unwrap()
                .as_nanos()
        )),
        camera_configurations: cameras.iter().map(crate::tests::configuration).collect(),
        ..Default::default()
    };
    let mut e = Engine::new(config);
    for c in cameras.iter().take(count) {
        e.apply(Action::CameraReady(
            c.key,
            SessionId(1),
            CameraEpoch(1),
            ClockId(0),
            true,
        ))
        .unwrap();
    }
    e
}

/// Explicit fixture, used only for installation and output-gate tests.
fn profiles() -> Vec<CalibrationProfile> {
    crate::demo::cameras()
        .unwrap()
        .iter()
        .map(|camera| {
            let mut p = crate::tests::profile(camera);
            p.method = CalibrationMethod::BodyAnchored;
            p.world = CalibrationWorld::BodyFloor;
            let residuals = BodyPixelResiduals {
                samples: 120,
                frames: 12,
                failed: 0,
                unavailable: 0,
                median_px: 1.0,
                p95_px: 2.0,
                rms_px: 1.2,
            };
            p.body_anchored = Some(BodyAnchoredMetadata {
                monocular: false,
                assumed_fov: false,
                incremental: false,
                space_id: "synthetic-installation-fixture".into(),
                height_m: 1.7,
                lag_s: 0.0,
                training: residuals.clone(),
                holdout: residuals,
                focal_relative_std: Some(0.01),
                world: BodyWorldConfidence {
                    standing_frames: 12,
                    ear_frames: 12,
                    contact_frames: 12,
                    scale_relative_mad: 0.01,
                    floor_mad_m: 0.01,
                    up_spread_deg: 1.0,
                    facing_concentration: 0.9,
                    anthropometric_ratio: 0.936,
                },
                confidence: CalibrationConfidence::IndependentMultiCamera,
                passed: true,
            });
            p.quality = mocap_calibration::quality::QualityReport {
                passed: true,
                validation_reprojection: None,
                criteria: vec![],
            };
            p.validate().unwrap();
            p
        })
        .collect()
}

#[test]
fn height_refusals_and_single_camera_collection() {
    let mut e = setup(1);
    for height in [f64::NAN, f64::INFINITY, 0.89, 2.31] {
        assert!(e.apply(Action::StartBodyCalibration(height)).is_err());
        assert!(e.body_session.is_none());
    }
    e.apply(Action::StartBodyCalibration(1.7)).unwrap();
    assert_eq!(e.body_session.as_ref().unwrap().bindings.len(), 1);
    e.body_session.as_ref().unwrap().cancel();
}

#[tokio::test]
async fn failed_solve_returns_gates_and_cancel_is_terminal() {
    let mut e = setup(3);
    e.apply(Action::StartBodyCalibration(1.7)).unwrap();
    let s = e.body_session.as_ref().unwrap().clone();
    assert_eq!(s.bindings.len(), 3);
    assert!(e.apply(Action::StartVrCalibration).is_err());
    s.finish().unwrap();
    let deadline = Instant::now() + Duration::from_secs(5);
    while s.status()["phase"] != "failed" {
        assert!(Instant::now() < deadline);
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
    assert_eq!(s.status()["result"]["passed"], false);
    assert!(
        s.status()["result"]["failed_gates"]
            .as_array()
            .unwrap()
            .contains(&json!("TooFewSharedFrames"))
    );
    assert!(s.accept().await.is_err());
    s.fail("collection_queue_capacity");
    e.apply(Action::CancelBodyCalibration).unwrap();
    assert_eq!(s.status()["phase"], "cancelled");
    s.fail("late_worker_failure");
    assert_eq!(s.status()["phase"], "cancelled");
    assert!(s.finish().is_err());
    assert!(s.accept().await.is_err());
}

#[test]
fn body_install_requires_review_preserves_world_and_accepts_rigid_vr_alignment() {
    let mut e = setup(3);
    e.apply(Action::StartBodyCalibration(1.7)).unwrap();
    let s = e.body_session.as_ref().unwrap().clone();
    assert!(
        e.apply(Action::CommitBodyCalibration(s.generation, profiles()))
            .is_err()
    );
    // Installation fixture isolates the engine commit from numerical solver accuracy.
    s.set_phase("done");
    e.apply(Action::CommitBodyCalibration(s.generation, profiles()))
        .unwrap();
    assert_eq!(s.status()["phase"], "accepted");
    assert_eq!(e.installed.len(), 3);
    assert_eq!(e.floor_y, Some(0.0));
    assert!(e.body_world());
    assert!(!e.vr_world());
    assert!(e.alignment_transform().is_none());
    assert!(e.require_board_world().is_ok());
    assert!(e.apply(Action::StartAutoAlignment).is_ok());
    e.apply(Action::CancelAlignment).unwrap();
    let board = crate::tests::profile(&crate::demo::cameras().unwrap()[0]);
    assert!(
        e.apply(Action::Import(board.configuration.camera, Box::new(board)))
            .is_err()
    );
    let input = AlignmentStart {
        tip_offset_m: [0.0; 3],
        points: vec![
            AlignmentPoint {
                id: "a".into(),
                board_xyz_m: [0.0, 0.0, 0.0],
            },
            AlignmentPoint {
                id: "b".into(),
                board_xyz_m: [0.2, 0.0, 0.0],
            },
            AlignmentPoint {
                id: "c".into(),
                board_xyz_m: [0.0, 0.2, 0.0],
            },
            AlignmentPoint {
                id: "v".into(),
                board_xyz_m: [0.2, 0.2, 0.0],
            },
        ],
        validation_point_ids: vec!["v".into()],
    };
    e.apply(Action::StartAlignment(input)).unwrap();
    let world_to_vr = RigidTransform {
        rotation: Quat::identity(),
        translation: Vec3::new(0.2, 0.0, -0.1),
    };
    e.apply(Action::CommitAlignment(
        e.alignment_generation,
        Box::new(AlignmentReport {
            vr_source: Default::default(),
            world_to_vr,
            tip: ControllerTip {
                offset_m: Vec3::zeros(),
                offset_uncertainty_m: 0.0,
            },
            contacts: vec![],
            fit_residuals_m: vec![0.0; 3],
            validation_residuals_m: vec![0.0],
            passed: true,
        }),
    ))
    .unwrap();
    assert_eq!(
        e.alignment_transform().unwrap().translation,
        world_to_vr.translation
    );
}

#[test]
fn no_vr_output_gate_and_unaligned_body_floor_never_enable_osc() {
    let mut e = setup(3);
    for p in profiles() {
        e.apply(Action::Import(p.configuration.camera, Box::new(p)))
            .unwrap();
    }
    assert_eq!(
        e.osc_disabled_reason(true, false, false),
        Some("vr_not_available")
    );
    e.input(Input::Vr(
        Some(crate::VrSource::VrchatOsc),
        VrPoseSample {
            device: VrDevice::Head,
            pose: Pose3::identity(),
            received_at: HostClock::now(),
        },
    ));
    assert_eq!(
        e.osc_disabled_reason(true, false, false),
        Some("alignment_required")
    );
    assert!(e.alignment_transform().is_none());
}

#[allow(dead_code)]
#[path = "../../../crates/calibration/tests/body_anchored_support/mod.rs"]
mod body_fixture;

#[tokio::test]
async fn real_body_worker_solve_accepts_two_known_cameras_without_any_vr() {
    let fixture = body_fixture::Fixture::new(2, 24.0, 0.0, false, false);
    let cameras: Vec<_> = fixture
        .models
        .iter()
        .enumerate()
        .map(|(i, model)| mocap_synthetic_input::rig::VirtualCamera {
            key: body_fixture::key(i),
            model: *model,
            stream: Default::default(),
        })
        .collect();
    let unique = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let directory =
        std::env::temp_dir().join(format!("mocap-body-worker-{}-{unique}", std::process::id()));
    let config = Config {
        data_dir: directory.clone(),
        auto_download_models: false,
        camera_configurations: cameras.iter().map(crate::tests::configuration).collect(),
        ..Default::default()
    };
    let mut e = Engine::new(config);
    for c in &cameras {
        e.apply(Action::CameraReady(
            c.key,
            SessionId(1),
            CameraEpoch(1),
            ClockId(0),
            true,
        ))
        .unwrap();
        e.intrinsic_profiles.insert(
            c.key,
            calib::IntrinsicProfile {
                configuration: crate::tests::configuration(c),
                intrinsics: c.model.intrinsics,
                validation: mocap_calibration::quality::ReprojectionStatistics::from_residuals(
                    &[0.0; 32],
                )
                .unwrap(),
            },
        );
    }
    e.apply(Action::StartBodyCalibration(body_fixture::HEIGHT))
        .unwrap();
    let session = e.body_session.as_ref().unwrap().clone();
    for n in 0..fixture.streams[0].len() {
        for (i, stream) in fixture.streams.iter().enumerate() {
            let f = &stream[n];
            e.input(Input::Observation(Pose2DObservation {
                details: Vec::new(),
                camera: body_fixture::key(i),
                epoch: CameraEpoch(1),
                sequence: n as u64,
                model_id: "synthetic-body".into(),
                intrinsics_revision: 1,
                image_size: fixture.models[i].intrinsics.size,
                frame_time: HostTime::from_secs_f64(f.time),
                frame_time_uncertainty_ns: 1_000_000,
                timestamp_kind: TimestampKind::Sensor,
                received_at: HostClock::now(),
                joints: f
                    .points
                    .iter()
                    .map(|&(joint, u, v, score)| Observation2D {
                        joint,
                        u: u as f32,
                        v: v as f32,
                        score,
                        visibility: None,
                    })
                    .collect(),
            }));
        }
    }
    session.finish().unwrap();
    let deadline = Instant::now() + Duration::from_secs(60);
    loop {
        let status = session.status();
        if status["phase"] == "done" {
            break;
        }
        assert_ne!(
            status["phase"], "failed",
            "real synthetic solve failed: {status}"
        );
        assert!(Instant::now() < deadline, "solve timed out: {status}");
        tokio::time::sleep(Duration::from_millis(20)).await;
    }
    let profiles = session.accept().await.unwrap();
    assert_eq!(profiles.len(), 2);
    for p in &profiles {
        assert_eq!(p.world, CalibrationWorld::BodyFloor);
        assert_eq!(
            CalibrationProfile::from_json(&p.to_json().unwrap()).unwrap(),
            *p
        );
    }
    e.apply(Action::CommitBodyCalibration(session.generation, profiles))
        .unwrap();
    assert_eq!(e.installed.len(), 2);
    assert_eq!(e.floor_y, Some(0.0));
    assert!(e.vr.iter().all(Option::is_none));
    assert!(e.alignment_transform().is_none());
    assert_eq!(
        e.osc_disabled_reason(true, false, false),
        Some("vr_not_available")
    );
    let now = HostClock::now();
    let output = e.fusion.step(now);
    let preview = e.preview_snapshot(now, &output);
    assert_eq!(preview["world"], "body_floor");
    assert_eq!(preview["floor_y"], 0.0);
    drop(e);
    session.cancel();
    let _ = std::fs::remove_dir_all(directory);
}

#[test]
fn snapshot_contention_keeps_alignment_gated_and_camera_loss_is_explicit() {
    let mut e = setup(2);
    e.apply(Action::StartBodyCalibration(1.7)).unwrap();
    let session = e.body_session.as_ref().unwrap().clone();
    let lock = session.snapshot.write().unwrap();
    assert!(e.body_busy());
    assert!(e.alignment_transform().is_none());
    drop(lock);
    e.apply(Action::CameraLost(CameraKey {
        device: DeviceId::LOCAL,
        index: 0,
    }))
    .unwrap();
    let status = session.status();
    assert_eq!(status["phase"], "failed");
    assert_eq!(status["error"], "camera_changed");
    assert!(session.is_canceled());
    assert!(!e.body_busy());
}

#[test]
fn addition_requires_new_target_and_preserves_reference_bindings() {
    let mut e = setup(3);
    let p = profiles().remove(0);
    let key = p.configuration.camera;
    e.install_profile(key, p.clone(), HostClock::now(), true);
    assert!(e.apply(Action::AddBodyCamera(key)).is_err());
    let target = CameraKey {
        device: DeviceId::LOCAL,
        index: 1,
    };
    e.apply(Action::AddBodyCamera(target)).unwrap();
    let s = e.body_session.as_ref().unwrap().clone();
    assert_eq!(s.status()["mode"], "add_camera");
    assert_eq!(s.bindings.len(), 2);
    assert_eq!(s.addition.as_ref().unwrap().profiles[&key], p);
    assert_eq!(e.profiles[&key], p);
    e.apply(Action::CameraLost(key)).unwrap();
    assert_eq!(s.status()["error"], "camera_changed");
    assert!(s.is_canceled());
}

async fn await_body_done(s: &body_calib::Session) {
    let deadline = Instant::now() + Duration::from_secs(120);
    while s.status()["phase"] != "done" {
        let status = s.status();
        assert_ne!(status["phase"], "failed", "{status}");
        assert!(Instant::now() < deadline, "{status}");
        tokio::time::sleep(Duration::from_millis(10)).await;
    }
}

#[test]
fn changed_reference_cannot_commit_or_persist_an_addition() {
    let mut e = setup(2);
    let fixtures = profiles();
    let reference = fixtures[0].configuration.camera;
    let target = fixtures[1].configuration.camera;
    e.install_profile(reference, fixtures[0].clone(), HostClock::now(), true);
    e.apply(Action::AddBodyCamera(target)).unwrap();
    let s = e.body_session.as_ref().unwrap().clone();
    s.set_phase("done");
    e.cameras.get_mut(&reference).unwrap().epoch = CameraEpoch(2);
    assert!(
        e.apply(Action::CommitBodyCalibration(
            s.generation,
            vec![fixtures[1].clone()]
        ))
        .is_err()
    );
    assert!(!e.config.data_dir.exists());
    assert_eq!(e.installed.len(), 1);
    s.cancel();
}

#[tokio::test]
async fn single_camera_demo_calibration_installs_and_fuses_without_vr() {
    let mut e = setup(1);
    let directory = std::env::temp_dir().join(format!("mocap-body-one-{}", std::process::id()));
    e.config.data_dir = directory.clone();
    e.apply(Action::StartBodyCalibration(1.74)).unwrap();
    let s = e.body_session.as_ref().unwrap().clone();
    let camera = crate::demo::cameras().unwrap().remove(0);
    let mut observer = mocap_synthetic_input::observe::Observer::new(11);
    for frame in 0..1050 {
        let time = HostTime::from_secs_f64(1.0 + frame as f64 / 30.0);
        let o = observer
            .observe(&camera, &crate::demo::truth(time), frame)
            .observation;
        s.observation(&o);
    }
    s.finish().unwrap();
    await_body_done(&s).await;
    let profiles = s.accept().await.unwrap();
    assert_eq!(profiles.len(), 1);
    assert!(profiles[0].body_anchored.as_ref().unwrap().monocular);
    assert_eq!(
        profiles[0].body_anchored.as_ref().unwrap().confidence,
        CalibrationConfidence::SingleCameraUnverified
    );
    e.apply(Action::CommitBodyCalibration(
        s.generation,
        profiles.clone(),
    ))
    .unwrap();
    assert_eq!(e.installed.len(), 1);
    let p = &profiles[0];
    // Exercise calibrated fusion directly with fresh standing detections, no VR.
    let mut fusion = BodyFusion::new(FusionConfig::default());
    fusion.set_camera_epoch(
        camera.key,
        CameraModel {
            intrinsics: p.intrinsics,
            extrinsics: p.extrinsics,
        },
        1.0,
        CameraEpoch(1),
    );
    let mut output = mocap_body_fusion::FusionOutput::default();
    for frame in 0..60 {
        let time = HostTime::from_secs_f64(frame as f64 / 30.0);
        let mut o = observer
            .observe(&camera, &crate::demo::truth(time), frame)
            .observation;
        o.intrinsics_revision = p.intrinsics.revision;
        assert!(fusion.push_observation(o));
        fusion.step_into(time, &mut output);
    }
    assert!(
        output
            .joints
            .iter()
            .any(|j| j.position.is_some() && j.mode == TrackingMode::Monocular)
    );
    assert!(
        output
            .trackers
            .iter()
            .any(|p| p.quality != TrackingQuality::Lost)
    );
    s.cancel();
    drop(e);
    let _ = std::fs::remove_dir_all(directory);
}

#[tokio::test]
async fn incremental_registration_keeps_installed_camera_world_and_profiles() {
    check_incremental_registration(2, false).await;
}

#[tokio::test]
async fn incremental_registration_from_one_camera_is_low_confidence() {
    check_incremental_registration(1, true).await;
}

#[tokio::test]
async fn one_camera_registration_refuses_unexplained_depth_motion() {
    check_incremental_registration(1, false).await;
}

async fn check_incremental_registration(installed: usize, guided: bool) {
    let mut e = setup(3);
    let directory = std::env::temp_dir().join(format!(
        "mocap-body-add-{}-{installed}-{guided}",
        std::process::id()
    ));
    e.config.data_dir = directory.clone();
    let original: Vec<_> = profiles().into_iter().take(installed).collect();
    for p in &original {
        e.install_profile(p.configuration.camera, p.clone(), HostClock::now(), true);
    }
    let mut cameras: Vec<_> = crate::demo::cameras()
        .unwrap()
        .into_iter()
        .take(installed + 1)
        .collect();
    if installed == 1 && guided {
        // Add a nearby view (30 degrees), rather than assuming monocular depth
        // is accurate enough to explain a view from the opposite side.
        let mut pose = cameras[0].model.extrinsics;
        pose.rotation *= Quat::from_axis_angle(&Vec3::y_axis(), -30.0_f64.to_radians());
        cameras[1].model.extrinsics = pose;
    }
    let target = cameras[installed].key;
    if installed == 1 && guided {
        // A supplied target lens removes the planar focal/depth ambiguity.
        e.board_profiles
            .insert(target, crate::tests::profile(&cameras[installed]));
    }
    e.apply(Action::AddBodyCamera(target)).unwrap();
    let s = e.body_session.as_ref().unwrap().clone();
    let mut observers = [
        mocap_synthetic_input::observe::Observer::new(21),
        mocap_synthetic_input::observe::Observer::new(22),
        mocap_synthetic_input::observe::Observer::new(23),
    ];
    for frame in 0..700 {
        let time = HostTime::from_secs_f64(1.0 + frame as f64 / 20.0);
        let mut truth = crate::demo::truth(time);
        if installed == 1 && guided {
            // Guided lateral motion: one source cannot reconstruct arbitrary depth.
            truth = crate::demo::truth(HostTime(0));
            truth.time = time;
            let shift = Vec3::new(0.65 * (time.as_secs_f64() * 0.65).sin(), 0.0, 0.0);
            for point in &mut truth.joints {
                *point += shift;
            }
        }
        for (i, c) in cameras.iter().enumerate() {
            s.observation(&observers[i].observe(c, &truth, frame).observation);
        }
        if frame % 20 == 0 {
            tokio::time::sleep(Duration::from_millis(2)).await;
        }
    }
    s.finish().unwrap();
    if installed == 1 && !guided {
        let deadline = Instant::now() + Duration::from_secs(30);
        while !matches!(s.status()["phase"].as_str(), Some("done" | "failed")) {
            assert!(Instant::now() < deadline);
            tokio::time::sleep(Duration::from_millis(10)).await;
        }
        let status = s.status();
        assert_eq!(status["phase"], "failed", "{status}");
        assert!(
            status["result"]["failed_gates"]
                .as_array()
                .unwrap()
                .contains(&json!("ResidualTooHigh"))
        );
        assert!(s.accept().await.is_err());
        assert_eq!(e.installed.len(), 1);
        assert!(!directory.exists());
        s.cancel();
        return;
    }
    await_body_done(&s).await;
    let added = s.accept().await.unwrap();
    assert_eq!(added.len(), 1);
    let metadata = added[0].body_anchored.as_ref().unwrap();
    assert!(metadata.incremental);
    if installed == 1 {
        assert!(metadata.monocular);
        assert_eq!(
            metadata.confidence,
            CalibrationConfidence::SingleCameraUnverified
        );
    }
    assert_eq!(
        metadata.space_id,
        original[0].body_anchored.as_ref().unwrap().space_id
    );
    assert_eq!(
        metadata.height_m,
        original[0].body_anchored.as_ref().unwrap().height_m
    );
    e.apply(Action::CommitBodyCalibration(s.generation, added))
        .unwrap();
    assert_eq!(e.installed.len(), installed + 1);
    for p in original {
        assert_eq!(e.profiles[&p.configuration.camera], p);
    }
    assert_eq!(e.floor_y, Some(0.0));
    s.cancel();
    drop(e);
    let _ = std::fs::remove_dir_all(directory);
}
