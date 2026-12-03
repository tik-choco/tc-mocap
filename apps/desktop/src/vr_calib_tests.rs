//! Synthetic engine/session integration; no camera, GPU, or VR hardware.
use super::*;
use mocap_synthetic_input::rig::VirtualCamera;
use std::path::PathBuf;

const DEVICES: [VrDevice; 3] = [VrDevice::Head, VrDevice::LeftWrist, VrDevice::RightWrist];
const LAGS: [f64; 3] = [0.045, 0.033, 0.061];

struct Directory(PathBuf);
impl Directory {
    fn new() -> Self {
        let unique = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let path = std::env::temp_dir().join(format!(
            "mocap-vr-engine-test-{}-{unique}",
            std::process::id()
        ));
        std::fs::create_dir_all(&path).unwrap();
        Self(path)
    }
}
impl Drop for Directory {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

fn key(index: usize) -> CameraKey {
    CameraKey {
        device: DeviceId::LOCAL,
        index: index as u32,
    }
}

#[test]
fn collection_accepts_two_second_max_rate_burst_without_capacity_failure() {
    // Compress two seconds of maximum-rate input into an unpaced burst. This
    // exercises the real worker, including its idle progress publication.
    let bindings = (0..4)
        .map(|c| {
            let key = key(c);
            (
                key,
                vr_calib::Binding {
                    configuration: calib::configuration(
                        key,
                        ImageSize {
                            width: 1280,
                            height: 720,
                        },
                        "external",
                        true,
                    ),
                    epoch: CameraEpoch(1),
                    session: SessionId(1),
                    known: None,
                },
            )
        })
        .collect();
    let session = vr_calib::Session::start(
        Config {
            auto_download_models: false,
            ..Default::default()
        },
        1,
        bindings,
        Arc::new(AtomicBool::new(false)),
    )
    .unwrap();
    // A 180 Hz common timeline gives exactly 60 camera / 90 VR samples/s.
    for tick in 0..360 {
        let time = HostTime::from_secs_f64(tick as f64 / 180.0);
        if tick % 2 == 0 {
            for device in DEVICES {
                session.vr(VrPoseSample {
                    device,
                    pose: Pose3::identity(),
                    received_at: time,
                });
            }
        }
        if tick % 3 == 0 {
            for c in 0..4 {
                session.observation(&Pose2DObservation {
                    details: Vec::new(),
                    camera: key(c),
                    epoch: CameraEpoch(1),
                    sequence: tick as u64,
                    model_id: "synthetic-burst".into(),
                    intrinsics_revision: 1,
                    image_size: ImageSize {
                        width: 1280,
                        height: 720,
                    },
                    frame_time: time,
                    frame_time_uncertainty_ns: 1_000_000,
                    timestamp_kind: TimestampKind::Sensor,
                    received_at: time,
                    joints: [
                        Joint::LeftEar,
                        Joint::RightEar,
                        Joint::LeftWrist,
                        Joint::RightWrist,
                    ]
                    .into_iter()
                    .map(|joint| Observation2D {
                        joint,
                        u: 500.0,
                        v: 300.0,
                        score: 0.9,
                        visibility: None,
                    })
                    .collect(),
                });
            }
        }
    }
    let deadline = Instant::now() + Duration::from_secs(5);
    loop {
        let status = session.status();
        assert_eq!(status["phase"], "collecting", "burst failed: {status}");
        if status["progress"].as_array().is_some_and(|p| {
            p.len() == 4
                && p.iter().all(|c| {
                    c["samples"].as_array().is_some_and(|samples| {
                        samples.iter().all(|n| n.as_u64().is_some_and(|n| n >= 95))
                    })
                })
        }) {
            // Frame indices 13..=107 have the full +/-201 ms VR bracket.
            // Exact counts detect loss as well as a queue-capacity failure.
            for progress in status["progress"].as_array().unwrap() {
                assert_eq!(progress["samples"], json!([95, 95, 95]));
            }
            break;
        }
        assert!(
            Instant::now() < deadline,
            "burst was not ingested: {status}"
        );
        std::thread::sleep(Duration::from_millis(10));
    }
    session.cancel();
}

fn offsets() -> [Vec3; 3] {
    [
        Vec3::new(0.025, -0.07, 0.09),
        Vec3::new(0.03, -0.04, 0.07),
        Vec3::new(-0.025, -0.035, 0.075),
    ]
}

// Rich translation and independent device rotation identify both lag and local
// offsets. These model-exact trajectories match the calibration experiment's
// conventions, including projection of the head midpoint before splitting ears.
fn rich_pose(time: f64, device: usize) -> Pose3 {
    let phase = device as f64 * 1.3;
    let base = Vec3::new(
        1.15 * (0.71 * time).sin(),
        0.0,
        1.15 * (0.53 * time + 0.3).sin(),
    );
    let position = if device == 0 {
        base + Vec3::new(0.0, 1.65 + 0.2 * (0.91 * time).sin(), 0.0)
    } else {
        base + Vec3::new(
            if device == 1 { -0.45 } else { 0.45 } + 0.36 * (1.13 * time + phase).sin(),
            1.1 + 0.8 * (0.87 * time + phase).sin(),
            0.3 * (1.31 * time + phase).cos(),
        )
    };
    let swing = if device == 0 { 0.6 } else { 1.1 };
    Pose3 {
        position,
        rotation: Quat::from_euler_angles(
            swing * (1.07 * time + phase).sin(),
            swing * (0.79 * time + phase).cos(),
            swing * (1.37 * time + phase).sin(),
        ),
    }
}

fn standing_pose(_time: f64, device: usize) -> Pose3 {
    Pose3 {
        position: match device {
            0 => Vec3::new(0.0, 1.65, 0.0),
            1 => Vec3::new(-0.45, 1.1, 0.0),
            _ => Vec3::new(0.45, 1.1, 0.0),
        },
        rotation: Quat::from_euler_angles(0.1, 0.2, -0.1),
    }
}

fn camera(index: usize) -> VirtualCamera {
    let center = [
        Vec3::new(0.0, 1.4, 3.4),
        Vec3::new(3.3, 1.65, 0.2),
        Vec3::new(-2.5, 1.25, -2.5),
    ][index];
    let forward = (Vec3::new(0.0, 1.15, 0.0) - center).normalize();
    let right = forward.cross(&Vec3::y()).normalize();
    let down = forward.cross(&right);
    let rotation = Quat::from_matrix(&Mat3::from_columns(&[right, down, forward])).inverse();
    let scale = if index == 1 { 1.5 } else { 1.0 };
    let f = [770.0, 790.0, 750.0][index] * scale;
    VirtualCamera {
        key: key(index),
        model: CameraModel {
            intrinsics: Intrinsics {
                size: ImageSize {
                    width: (1280.0 * scale) as u32,
                    height: (720.0 * scale) as u32,
                },
                fx: f,
                fy: f,
                cx: (640.0 + [12.0, -9.0, 6.0][index]) * scale,
                cy: (360.0 + [-8.0, 7.0, 11.0][index]) * scale,
                distortion: Distortion {
                    k1: [-0.035, -0.025, -0.045][index],
                    ..Default::default()
                },
                revision: 1,
            },
            extrinsics: Extrinsics {
                rotation,
                translation: -(rotation * center),
            },
        },
        stream: Default::default(),
    }
}

fn raw_frame(
    index: usize,
    physical_time: f64,
    pose: fn(f64, usize) -> Pose3,
    feet: bool,
) -> Pose2DObservation {
    let camera = camera(index);
    let mut joints = Vec::new();
    let mut add = |joint, u: f64, v: f64| {
        if u >= 0.0
            && v >= 0.0
            && u < f64::from(camera.model.intrinsics.size.width)
            && v < f64::from(camera.model.intrinsics.size.height)
        {
            joints.push(Observation2D {
                joint,
                u: u as f32,
                v: v as f32,
                score: 0.95,
                visibility: Some(0.95),
            });
        }
    };
    for (device, offset) in offsets().iter().enumerate() {
        let pose = pose(physical_time, device);
        let target = Point3::from(pose.position + pose.rotation * offset);
        if let Some(pixel) = camera.model.project(&target) {
            if device == 0 {
                // Keep both ears in bounds together, preserving their midpoint.
                if pixel.x > 9.0 && pixel.x < f64::from(camera.model.intrinsics.size.width) - 9.0 {
                    add(Joint::LeftEar, pixel.x - 8.0, pixel.y);
                    add(Joint::RightEar, pixel.x + 8.0, pixel.y);
                }
            } else {
                add(
                    if device == 1 {
                        Joint::LeftWrist
                    } else {
                        Joint::RightWrist
                    },
                    pixel.x,
                    pixel.y,
                );
            }
        }
    }
    if feet {
        for (joint, point) in [
            (Joint::LeftShoulder, Vec3::new(-0.2, 1.4, 0.0)),
            (Joint::RightShoulder, Vec3::new(0.2, 1.4, 0.0)),
            (Joint::LeftElbow, Vec3::new(-0.4, 1.25, 0.0)),
            (Joint::RightElbow, Vec3::new(0.4, 1.25, 0.0)),
            (Joint::LeftHip, Vec3::new(-0.14, 0.85, 0.0)),
            (Joint::RightHip, Vec3::new(0.14, 0.85, 0.0)),
            (Joint::LeftKnee, Vec3::new(-0.14, 0.4, 0.0)),
            (Joint::RightKnee, Vec3::new(0.14, 0.4, 0.0)),
            (Joint::LeftAnkle, Vec3::new(-0.14, 0.0, 0.0)),
            (Joint::RightAnkle, Vec3::new(0.14, 0.0, 0.0)),
            (Joint::LeftHeel, Vec3::new(-0.15, -0.1, 0.0)),
            (Joint::LeftBigToe, Vec3::new(-0.15, -0.1, -0.2)),
            (Joint::RightHeel, Vec3::new(0.15, -0.1, 0.0)),
            (Joint::RightBigToe, Vec3::new(0.15, -0.1, -0.2)),
        ] {
            if let Some(pixel) = camera.model.project(&Point3::from(point)) {
                add(joint, pixel.x, pixel.y);
            }
        }
    }
    Pose2DObservation {
        details: Vec::new(),
        camera: camera.key,
        epoch: CameraEpoch(1),
        sequence: (physical_time * 1000.0).round() as u64,
        model_id: "synthetic-raw".into(),
        intrinsics_revision: 1,
        image_size: camera.model.intrinsics.size,
        frame_time: HostTime::from_secs_f64(physical_time - LAGS[index]),
        frame_time_uncertainty_ns: 1_000_000,
        timestamp_kind: TimestampKind::Sensor,
        received_at: HostTime::from_secs_f64(physical_time + 0.02),
        joints,
    }
}

fn ready(engine: &mut Engine) {
    for index in 0..3 {
        engine
            .apply(Action::CameraReady(
                key(index),
                SessionId(1),
                CameraEpoch(1),
                ClockId(7),
                true,
            ))
            .unwrap();
    }
}

fn collect_raw(engine: &mut Engine, session: &vr_calib::Session) {
    collect_raw_at(engine, session, 0.0);
}

fn collect_raw_at(engine: &mut Engine, session: &vr_calib::Session, start: f64) {
    // 100 Hz received VR, 20 Hz camera source frames, 36 seconds of motion.
    // Wall-clock pacing leaves ample service time for the bounded 256-command
    // worker queue; no private command injection or forged report is involved.
    for tick in 0..=3780 {
        let time = start + tick as f64 * 0.01;
        for (device, kind) in DEVICES.iter().enumerate() {
            engine.input(Input::Vr(
                Some(crate::VrSource::VrchatOsc),
                VrPoseSample {
                    device: *kind,
                    pose: rich_pose(time, device),
                    received_at: HostTime::from_secs_f64(time),
                },
            ));
        }
        if tick % 5 == 0 {
            let keys: BTreeSet<_> = engine
                .installed
                .iter()
                .chain(session.bindings.keys())
                .copied()
                .collect();
            for key in keys {
                if !engine.installed.contains(&key) && !(100..=3700).contains(&tick) {
                    continue;
                }
                let index = key.index as usize;
                let physical = if engine.installed.contains(&key) {
                    time - 0.01
                } else {
                    time
                };
                engine.input(Input::Observation(raw_frame(
                    index, physical, rich_pose, false,
                )));
            }
            engine.update_space(HostTime::from_secs_f64(time + 0.02));
        }
        std::thread::sleep(Duration::from_millis(1));
        if tick % 100 == 0 {
            let status = session.status();
            assert_ne!(status["phase"], "failed", "raw collection failed: {status}");
        }
    }
    // Drain the final small batch before the non-blocking Finish enqueue.
    std::thread::sleep(Duration::from_millis(30));
}

fn track_raw(engine: &mut Engine, start: f64, duration: f64, disagreement: Vec3) {
    for tick in 0..=(duration * 100.0).round() as usize {
        let time = start + tick as f64 * 0.01;
        for (device, kind) in DEVICES.iter().enumerate() {
            let mut pose = standing_pose(time, device);
            pose.position += disagreement;
            engine.input(Input::Vr(
                Some(crate::VrSource::VrchatOsc),
                VrPoseSample {
                    device: *kind,
                    pose,
                    received_at: HostTime::from_secs_f64(time),
                },
            ));
        }
        if tick % 5 == 0 {
            // VR history already brackets the corrected camera time. It must
            // not be extrapolated from the latest controller packet.
            for index in engine
                .installed
                .iter()
                .map(|key| key.index as usize)
                .collect::<Vec<_>>()
            {
                engine.input(Input::Observation(raw_frame(
                    index,
                    time - 0.01,
                    standing_pose,
                    true,
                )));
            }
            engine.update_space(HostTime::from_secs_f64(time + 0.02));
            engine.fusion.step(HostTime::from_secs_f64(time + 0.02));
        }
    }
}

#[test]
fn single_camera_solve_floor_osc_and_incremental_second_camera() {
    let directory = Directory::new();
    let cameras: Vec<_> = (0..2).map(camera).collect();
    let mut engine = Engine::new(Config {
        data_dir: directory.0.clone(),
        auto_download_models: false,
        camera_configurations: cameras.iter().map(crate::tests::configuration).collect(),
        ..Default::default()
    });
    engine
        .apply(Action::CameraReady(
            key(0),
            SessionId(1),
            CameraEpoch(1),
            ClockId(7),
            true,
        ))
        .unwrap();
    for c in &cameras {
        let p = crate::tests::profile(c);
        engine.intrinsic_profiles.insert(
            c.key,
            calib::IntrinsicProfile {
                configuration: p.configuration.clone(),
                intrinsics: p.intrinsics,
                validation: p.quality.validation_reprojection.clone().unwrap(),
            },
        );
    }
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_time()
        .build()
        .unwrap();
    let review = |s: &vr_calib::Session| {
        s.finish().unwrap();
        let deadline = Instant::now() + Duration::from_secs(240);
        while s.status()["phase"] != "review" {
            let status = s.status();
            assert_ne!(status["phase"], "failed", "{status}");
            assert!(Instant::now() < deadline, "{status}");
            std::thread::sleep(Duration::from_millis(20));
        }
        assert_eq!(s.status()["result"]["validation"], "single_camera");
        runtime.block_on(s.accept()).unwrap()
    };
    engine.apply(Action::StartVrCalibration).unwrap();
    let first = engine.vr_session.clone().unwrap();
    assert_eq!(first.bindings.len(), 1);
    collect_raw(&mut engine, &first);
    let profiles = review(&first);
    let original = profiles[0].clone();
    engine
        .apply(Action::CommitVrCalibration(first.generation, profiles))
        .unwrap();
    let start = HostClock::now().as_secs_f64().max(40.0) + 2.0;
    track_raw(&mut engine, start, 4.0, Vec3::zeros());
    let status = engine.space_status.as_ref().unwrap();
    assert_eq!(
        status.floor.state,
        vr_space::FloorState::Ready,
        "{:?}",
        status.floor
    );
    assert!(status.floor.low_confidence);
    assert_eq!(
        status.monitor.state,
        vr_space::MonitorState::Confirmed,
        "{:?}",
        status.monitor
    );
    assert_eq!(engine.osc_disabled_reason(true, true, true), None);
    let at = HostTime::from_secs_f64(start + 4.02);
    let output = engine.fusion.step(at);
    assert!(
        output
            .trackers
            .iter()
            .any(|t| t.quality != TrackingQuality::Lost),
        "stats={:?}, camera={:?}, trackers={:?}",
        output.stats,
        engine.fusion.camera_stats(key(0)),
        output
            .trackers
            .iter()
            .map(|t| (t.role, t.quality, t.rotation_quality, t.observation_age_s))
            .collect::<Vec<_>>()
    );
    assert_eq!(vr_space::accuracy(&output, 1)["level"], "low");
    let receiver = std::net::UdpSocket::bind("127.0.0.1:0").unwrap();
    receiver
        .set_read_timeout(Some(Duration::from_secs(1)))
        .unwrap();
    let target = OscTarget::new();
    target
        .update(
            receiver.local_addr().unwrap(),
            &mocap_vrchat_bridge::AddressPolicy::loopback(),
            Duration::from_secs(5),
        )
        .unwrap();
    let mut sink = OscTrackerSink::bind_pcvr(false, target, Default::default()).unwrap();
    sink.send(at, &output.trackers).unwrap();
    let mut packet = [0; 4096];
    let length = receiver
        .recv(&mut packet)
        .expect("single-camera OSC bundle");
    let (_, rosc::OscPacket::Bundle(bundle)) =
        rosc::decoder::decode_udp(&packet[..length]).unwrap()
    else {
        panic!("expected OSC bundle")
    };
    let available = output
        .trackers
        .iter()
        .filter(|t| {
            t.quality != TrackingQuality::Lost && t.rotation_quality != TrackingQuality::Lost
        })
        .count();
    assert_eq!(bundle.content.len(), available * 2);
    assert!(available > 0);

    engine
        .apply(Action::CameraReady(
            key(1),
            SessionId(1),
            CameraEpoch(1),
            ClockId(7),
            true,
        ))
        .unwrap();
    engine.apply(Action::StartVrCalibration).unwrap();
    let second = engine.vr_session.clone().unwrap();
    assert_eq!(
        second.bindings.keys().copied().collect::<Vec<_>>(),
        vec![key(1)]
    );
    assert_eq!(second.retained.len(), 1);
    assert_eq!(engine.profiles[&key(0)], original);
    assert_eq!(
        engine.osc_disabled_reason(true, true, true),
        None,
        "collecting a new camera must keep OSC available"
    );
    collect_raw_at(&mut engine, &second, start + 4.05);
    let profiles = review(&second);
    assert_eq!(
        engine.osc_disabled_reason(true, true, true),
        None,
        "review must preserve the installed world: {:?}",
        engine.space_status
    );
    assert_eq!(
        profiles[0].vr_anchored.as_ref().unwrap().offsets_m,
        original.vr_anchored.as_ref().unwrap().offsets_m
    );
    engine
        .apply(Action::CommitVrCalibration(second.generation, profiles))
        .unwrap();
    assert_eq!(engine.profiles[&key(0)], original);
    assert_eq!(engine.installed.len(), 2);
    assert_eq!(engine.osc_disabled_reason(true, true, true), None);
    let later = HostClock::now().as_secs_f64().max(start + 45.0) + 2.0;
    track_raw(&mut engine, later, 5.0, Vec3::zeros());
    let output = engine.fusion.step(HostTime::from_secs_f64(later + 5.02));
    assert_eq!(
        vr_space::accuracy(&output, 2)["level"],
        "medium",
        "{:?}",
        output.stats
    );
    assert!(!engine.space_status.as_ref().unwrap().floor.low_confidence);
    // Isolate the single-camera guard again; a persistent recenter must latch.
    engine.remove(key(1));
    track_raw(&mut engine, later + 6.0, 3.0, Vec3::new(0.5, 0.0, 0.0));
    assert_eq!(
        engine.osc_disabled_reason(true, true, true),
        Some("recalibration_required")
    );
}

#[test]
fn raw_vr_session_accepts_real_solve_gates_floor_monitor_and_reuse() {
    let directory = Directory::new();
    let cameras: Vec<_> = (0..3).map(camera).collect();
    let config = Config {
        data_dir: directory.0.clone(),
        auto_download_models: false,
        camera_configurations: cameras.iter().map(crate::tests::configuration).collect(),
        ..Default::default()
    };
    let mut engine = Engine::new(config.clone());
    ready(&mut engine);
    for camera in &cameras {
        let board = crate::tests::profile(camera);
        board.validate().unwrap();
        // Reuse only known intrinsics. Do not install a board world alongside
        // the forthcoming VR world, and do not fabricate a VR passed report.
        if camera.key == key(0) {
            engine.intrinsic_profiles.insert(
                camera.key,
                calib::IntrinsicProfile {
                    configuration: board.configuration.clone(),
                    intrinsics: board.intrinsics,
                    validation: board.quality.validation_reprojection.clone().unwrap(),
                },
            );
        } else {
            engine.board_profiles.insert(camera.key, board);
            engine.board_epochs.insert(camera.key, CameraEpoch(1));
        }
    }
    engine.apply(Action::StartVrCalibration).unwrap();
    let session = engine.vr_session.as_ref().unwrap().clone();
    assert_eq!(session.bindings.len(), 3);
    assert!(
        session
            .bindings
            .values()
            .all(|binding| binding.known.is_some())
    );
    assert!(engine.alignment_transform().is_none());
    collect_raw(&mut engine, &session);
    let finish_started = Instant::now();
    session.finish().unwrap();
    assert!(
        finish_started.elapsed() < Duration::from_secs(1),
        "Finish must enqueue, not solve on the engine thread"
    );
    let deadline = Instant::now() + Duration::from_secs(240);
    loop {
        let status = session.status();
        if status["phase"] == "review" {
            break;
        }
        assert_ne!(
            status["phase"], "failed",
            "default solver gates failed: {status}"
        );
        assert!(
            Instant::now() < deadline,
            "off-thread solver timed out: {status}"
        );
        std::thread::sleep(Duration::from_millis(20));
    }
    assert_eq!(session.status()["result"]["passed"], true);
    assert!(
        engine.alignment_transform().is_none(),
        "review is not acceptance"
    );
    let runtime = tokio::runtime::Builder::new_current_thread()
        .enable_time()
        .build()
        .unwrap();
    let profiles = runtime.block_on(session.accept()).unwrap();
    assert_eq!(profiles.len(), 3);
    for profile in &profiles {
        profile.validate().unwrap();
        assert_eq!(profile.world, CalibrationWorld::Vr);
        assert!(profile.vr_anchored.as_ref().unwrap().passed);
    }
    engine
        .apply(Action::CommitVrCalibration(
            session.generation,
            profiles.clone(),
        ))
        .unwrap();
    assert!(engine.vr_world());
    assert_eq!(engine.installed.len(), 3);
    assert!(
        engine.alignment_transform().is_none(),
        "accepted geometry still needs live floor and VR agreement"
    );
    assert!(
        engine
            .apply(Action::Import(
                key(0),
                Box::new(crate::tests::profile(&cameras[0]))
            ))
            .is_err(),
        "board/VR worlds must not mix"
    );
    assert!(engine.apply(Action::StartAutoAlignment).is_err());
    assert!(
        engine
            .profiles
            .values()
            .all(|profile| profile.world == CalibrationWorld::Vr)
    );

    let start = HostClock::now().as_secs_f64().max(40.0) + 2.0;
    track_raw(&mut engine, start, 4.0, Vec3::zeros());
    let status = engine.space_status.as_ref().unwrap();
    assert_eq!(
        status.floor.state,
        vr_space::FloorState::Ready,
        "{:?}",
        status.floor
    );
    assert_eq!(
        status.monitor.state,
        vr_space::MonitorState::Confirmed,
        "{:?}",
        status.monitor
    );
    assert!((engine.floor_y.unwrap() + 0.1).abs() < 0.02);
    let transform = engine
        .alignment_transform()
        .expect("live accepted VR world permits the OSC alignment transform");
    assert!(transform.translation.norm() < 1e-12);
    assert!(transform.rotation.angle() < 1e-12);

    engine
        .apply(Action::BoardFloor(key(1)))
        .expect("same-epoch board floor override");
    engine.board_epochs.insert(key(1), CameraEpoch(99));
    assert!(
        engine.apply(Action::BoardFloor(key(1))).is_err(),
        "a different camera epoch must not carry a floor reference"
    );

    track_raw(&mut engine, start + 4.01, 2.0, Vec3::new(0.4, 0.0, 0.0));
    assert_eq!(
        engine.space_status.as_ref().unwrap().monitor.state,
        vr_space::MonitorState::RecalibrationRequired
    );
    assert!(
        engine.alignment_transform().is_none(),
        "persistent VR disagreement must close the OSC gate"
    );
    track_raw(&mut engine, start + 6.02, 1.5, Vec3::zeros());
    assert_eq!(
        engine.space_status.as_ref().unwrap().monitor.state,
        vr_space::MonitorState::RecalibrationRequired
    );
    assert!(
        engine.alignment_transform().is_none(),
        "agreement must not silently clear the recalibration latch"
    );

    let mut restored = Engine::new(config);
    ready(&mut restored);
    for profile in &profiles {
        let key = profile.configuration.camera;
        let saved = std::fs::read_to_string(
            directory
                .0
                .join("calibration")
                .join(format!("{}-{}.json", key.device.0, key.index)),
        )
        .unwrap();
        let saved = CalibrationProfile::from_json(&saved).unwrap();
        assert_eq!(&saved, profile);
        restored.apply(Action::Restore(Box::new(saved))).unwrap();
    }
    assert!(restored.vr_world());
    assert_eq!(restored.installed.len(), 3);
    restored.update_space(HostTime::from_secs_f64(start + 8.0));
    let status = restored.space_status.as_ref().unwrap();
    assert_eq!(status.monitor.state, vr_space::MonitorState::Pending);
    assert_eq!(status.floor.state, vr_space::FloorState::Pending);
    assert!(
        restored.alignment_transform().is_none(),
        "persisted profiles cannot restore live confirmation or floor evidence"
    );
}
