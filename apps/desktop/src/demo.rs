//! Hardware-free inputs. Truth profiles are synthetic fixtures, never measured calibrations.
use crate::{
    Error, Result,
    engine::{Action, Control, Input},
};
use mocap_calibration::{
    profile::{CalibrationMethod, CalibrationProfile, CalibrationWorld, VrAnchoredMetadata},
    quality::QualityReport,
    vr_anchored::{CalibrationConfidence, PixelResiduals, VrAnchoredConfig},
};
use mocap_core::*;
use mocap_synthetic_input::{
    motion::{GroundTruth, Motion},
    observe::Observer,
    rig::{self, Resolution, VirtualCamera},
    skeleton::Skeleton,
    vr::{VrConfig, VrGenerator},
};
use std::{
    sync::atomic::Ordering,
    time::{Duration, Instant},
};

pub(crate) fn cameras() -> Result<Vec<VirtualCamera>> {
    let count = demo_camera_count(std::env::var("MOCAP_DEMO_CAMERAS").ok().as_deref())?;
    cameras_with_count(count)
}

fn demo_camera_count(value: Option<&str>) -> Result<usize> {
    match value {
        None => Ok(3),
        Some("1") => Ok(1),
        Some("2") => Ok(2),
        Some("3") => Ok(3),
        _ => Err(Error::Invalid("MOCAP_DEMO_CAMERAS must be 1, 2 or 3")),
    }
}

fn cameras_with_count(count: usize) -> Result<Vec<VirtualCamera>> {
    let mut cameras = rig::ring(3, 3.0, 1.45, 1.75, Resolution::Hd720)
        .map_err(|_| Error::Invalid("invalid demo rig"))?;
    for (i, c) in cameras.iter_mut().enumerate() {
        // Convert the exact orthonormal basis directly; iterative matrix extraction
        // can stall near the first camera's half-turn orientation.
        let center = c.model.extrinsics.center().coords;
        let forward = (Vec3::new(0.0, 0.875, 0.0) - center).normalize();
        let right = forward.cross(&Vec3::y()).normalize();
        let down = forward.cross(&right);
        let basis = Mat3::from_rows(&[right.transpose(), down.transpose(), forward.transpose()]);
        let rotation =
            Quat::from_rotation_matrix(&nalgebra::Rotation3::from_matrix_unchecked(basis));
        c.model.extrinsics = Extrinsics {
            rotation,
            translation: -(rotation * center),
        };
        c.key = CameraKey {
            device: DeviceId::LOCAL,
            index: i as u32,
        };
        c.stream.pixel_noise_std = 1.0;
        c.stream.delivery_latency_s = 0.001;
    }
    cameras.truncate(count);
    Ok(cameras)
}

/// A continuous 24-second loop: three seconds upright, then articulated motion.
pub(crate) fn truth(time: HostTime) -> GroundTruth {
    let t = time.as_secs_f64();
    let local = t.rem_euclid(24.0);
    let walking = (local - 3.0).max(0.0);
    let smooth = |x: f64| {
        let x = x.clamp(0.0, 1.0);
        x * x * (3.0 - 2.0 * x)
    };
    // A complete loop fits in the first 70% of a 35-second collection, so
    // upright evidence stays in training even when collection starts mid-loop.
    let moving = smooth(walking) * smooth(24.0 - local);
    let phase = std::f64::consts::TAU * walking / 21.0;
    let skeleton = Skeleton { height_m: 1.74 };
    let mut truth = Motion::WalkInPlace {
        cycle_s: 2.0,
        lift_m: 0.10 * moving,
    }
    .sample(&skeleton, walking);
    // Extend the standing knees without changing either leg link. Walking
    // lowers the pelvis; only upright frames should supply height evidence.
    truth.trackers[0].pose.position.y = (0.546 - 0.024 * moving) * skeleton.height_m;
    truth.joints = skeleton.articulate(
        truth.trackers[0].pose,
        [truth.trackers[1].pose, truth.trackers[2].pose],
    );
    // Synthetic ears at 0.936 * stature when upright, matching the documented
    // height assumption. Keep this rigid head offset throughout the loop.
    for joint in [
        Joint::Nose,
        Joint::LeftEye,
        Joint::RightEye,
        Joint::LeftEar,
        Joint::RightEar,
    ] {
        truth.joints[joint.index()].y -= 0.030 * skeleton.height_m;
    }
    for (shoulder, elbow, wrist, side) in [
        (
            Joint::LeftShoulder,
            Joint::LeftElbow,
            Joint::LeftWrist,
            -1.0,
        ),
        (
            Joint::RightShoulder,
            Joint::RightElbow,
            Joint::RightWrist,
            1.0,
        ),
    ] {
        let upper = truth.joints[elbow.index()] - truth.joints[shoulder.index()];
        let lower = truth.joints[wrist.index()] - truth.joints[elbow.index()];
        let swing = moving * (side * 1.40 * (walking * 3.1).sin() + 0.35 * (phase * 2.0).sin());
        let rotation = Quat::from_euler_angles(
            swing,
            0.0,
            side * moving * (0.35 + 0.35 * (phase * 2.0).sin()),
        );
        let bend = Quat::from_axis_angle(
            &Vec3::x_axis(),
            moving * (0.45 + 0.25 * (walking * 1.7).sin()),
        );
        truth.joints[elbow.index()] = truth.joints[shoulder.index()] + rotation * upper;
        truth.joints[wrist.index()] = truth.joints[elbow.index()] + rotation * bend * lower;
    }
    let yaw = Quat::from_axis_angle(&Vec3::y_axis(), moving * 0.40 * phase.sin());
    let shift = moving * Vec3::new(0.75 * phase.sin(), 0.0, 0.65 * (phase * 2.0).sin());
    for joint in &mut truth.joints {
        *joint = yaw * *joint + shift;
    }
    for tracker in &mut truth.trackers {
        tracker.pose.position = yaw * tracker.pose.position + shift;
        tracker.pose.rotation = yaw * tracker.pose.rotation;
    }
    truth.time = time;
    for tracker in &mut truth.trackers {
        tracker.time = time;
    }
    // Refresh details and coarse face joints together after body-space motion.
    // The ear midpoint used by both calibration methods stays unchanged.
    mocap_synthetic_input::detail::DetailConfig {
        enabled: true,
        animate_body_head: true,
    }
    .apply(&mut truth);
    truth
}

fn orient_vr_sample(sample: &mut VrPoseSample, truth: &GroundTruth) {
    let phase = std::f64::consts::TAU * truth.time.as_secs_f64() / 16.0;
    let offset = match sample.device {
        VrDevice::Head => 0.0,
        VrDevice::LeftWrist => 1.0,
        VrDevice::RightWrist => -1.0,
    };
    sample.pose.rotation *= Quat::from_euler_angles(
        0.65 * (phase * 2.0 + offset).sin(),
        0.65 * (phase * 3.0 + offset).sin(),
        0.65 * (phase + offset).sin(),
    );
    if sample.device == VrDevice::Head {
        if let Some(details) = &truth.details {
            sample.pose.rotation = details.head.rotation;
        }
        let ears =
            (truth.joints[Joint::LeftEar.index()] + truth.joints[Joint::RightEar.index()]) * 0.5;
        sample.pose.position = ears - sample.pose.rotation * Vec3::new(0.0, 0.00625, 0.05625);
    }
    sample.received_at = truth.time;
}

pub(crate) fn profiles(vr_source: crate::config::VrSource) -> Result<Vec<CalibrationProfile>> {
    cameras()?
        .into_iter()
        .map(|camera| {
            let residuals = PixelResiduals {
                samples: [VrAnchoredConfig::default().min_samples_per_device; 3],
                median_px: 0.0,
                p95_px: 0.0,
                rms_px: 0.0,
                device_median_px: [0.0; 3],
                device_p95_px: [0.0; 3],
                outliers: [0; 3],
            };
            // Exact generated geometry; these zero residuals are fixture values, not a fit report.
            let p = CalibrationProfile {
                method: CalibrationMethod::VrAnchored,
                world: CalibrationWorld::Vr,
                vr_source,
                body_anchored: None,
                vr_anchored: Some(VrAnchoredMetadata {
                    vr_source,
                    space_id: "synthetic-demo".into(),
                    lag_s: 0.0,
                    offsets_m: [
                        Vec3::new(0.0, 0.00625, 0.05625),
                        Vec3::zeros(),
                        Vec3::zeros(),
                    ],
                    training: residuals.clone(),
                    holdout: residuals,
                    focal_std_px: 0.0,
                    principal_std_px: [0.0; 2],
                    lag_std_s: 0.0,
                    conditioning_ratio: 1.0,
                    confidence: CalibrationConfidence::IndependentMultiCamera,
                    cross_camera: None,
                    passed: true,
                }),
                configuration: crate::engine::calib::configuration(
                    camera.key,
                    camera.model.intrinsics.size,
                    "external",
                    true,
                ),
                intrinsics: camera.model.intrinsics,
                extrinsics: camera.model.extrinsics,
                quality: QualityReport {
                    passed: true,
                    validation_reprojection: None,
                    criteria: vec![],
                },
                created_at: "2026-01-01T00:00:00Z".into(),
            };
            p.validate()
                .map_err(|_| Error::Invalid("invalid demo profile"))?;
            Ok(p)
        })
        .collect()
}

pub(crate) fn start(control: Control, no_vr: bool) -> Result<std::thread::JoinHandle<()>> {
    let cameras = cameras()?;
    Ok(std::thread::Builder::new()
        .name("demo-input".into())
        .spawn(move || {
            // Commands precede frames on the engine's ordered lifecycle queue.
            for camera in &cameras {
                let actions = [
                    Action::CameraConfiguration(crate::engine::calib::configuration(
                        camera.key,
                        camera.model.intrinsics.size,
                        "external",
                        true,
                    )),
                    Action::CameraReady(camera.key, SessionId(1), CameraEpoch(1), ClockId(0), true),
                    Action::ClockStatus(camera.key, Some(1.0)),
                ];
                for action in actions {
                    if !control.notify(action) {
                        return;
                    }
                }
            }
            let mut observers = [Observer::new(11), Observer::new(12), Observer::new(13)];
            let mut vr = VrGenerator::new(14);
            let vr_config = VrConfig {
                fps: 60.0,
                latency_s: 0.001,
                ..Default::default()
            };
            let mut tick = 0u64;
            let period = Duration::from_secs_f64(1.0 / 60.0);
            let mut next = Instant::now();
            while !control.stop.load(Ordering::Acquire) {
                let now = HostClock::now();
                let truth = truth(now);
                for mut packet in vr.sample(&vr_config, &truth) {
                    orient_vr_sample(&mut packet.sample, &truth);
                    if !no_vr {
                        let _ = control.input.try_send(Input::Vr(None, packet.sample));
                    }
                }
                if tick.is_multiple_of(2) {
                    for (i, camera) in cameras.iter().enumerate() {
                        let mut obs = observers[i].observe(camera, &truth, tick / 2).observation;
                        obs.received_at = now;
                        // Rare weak detections exercise quality display without hiding the subject.
                        if (tick / 2 + i as u64).is_multiple_of(37)
                            && let Some(joint) = obs.joints.first_mut()
                        {
                            joint.score = 0.2;
                        }
                        let _ = control.input.try_send(Input::Observation(obs));
                    }
                }
                tick += 1;
                next += period;
                let instant = Instant::now();
                if next < instant {
                    next = instant + period;
                }
                std::thread::sleep(next.saturating_duration_since(instant));
            }
        })?)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_calibration::body_anchored::{BodyAnchoredCalibration, BodyAnchoredConfig};
    use mocap_calibration::vr_anchored::{VrAnchoredCalibration, VrAnchoredConfig};

    #[test]
    fn camera_count_keeps_nested_demo_geometry() {
        assert_eq!(demo_camera_count(None).unwrap(), 3);
        for count in 1..=3 {
            assert_eq!(demo_camera_count(Some(&count.to_string())).unwrap(), count);
            let cameras = cameras_with_count(count).unwrap();
            assert_eq!(cameras.len(), count);
            assert_eq!(cameras[0].model, cameras_with_count(3).unwrap()[0].model);
        }
        for invalid in ["", "0", "4", "-1", "x"] {
            assert!(demo_camera_count(Some(invalid)).is_err());
        }
    }

    #[test]
    #[ignore = "35-second demo VR streams; run explicitly in release"]
    fn demo_vr_calibration_passes() {
        let cameras = cameras().unwrap();
        let mut solver = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
        let mut observers = [Observer::new(11), Observer::new(12), Observer::new(13)];
        let mut vr = VrGenerator::new(14);
        let config = VrConfig {
            fps: 60.0,
            latency_s: 0.001,
            ..Default::default()
        };
        for c in &cameras {
            solver
                .add_camera(
                    c.key,
                    c.model.intrinsics.size.width,
                    c.model.intrinsics.size.height,
                    None,
                )
                .unwrap();
        }
        for frame in 0..2100 {
            let time = HostTime::from_secs_f64(frame as f64 / 60.0);
            let pose = truth(time);
            for mut packet in vr.sample(&config, &pose) {
                orient_vr_sample(&mut packet.sample, &pose);
                solver.push_vr(&packet.sample).unwrap();
            }
            if frame % 2 == 0 {
                for (i, c) in cameras.iter().enumerate() {
                    let obs = observers[i].observe(c, &pose, frame / 2).observation;
                    let points: Vec<_> = obs
                        .joints
                        .iter()
                        .map(|j| (j.joint, j.u as f64, j.v as f64, j.score))
                        .collect();
                    solver.push_keypoints(c.key, time, &points).unwrap();
                }
            }
        }
        for p in solver.progress() {
            println!(
                "demo VR camera={} cells={} hull={:.3}",
                p.camera.index, p.occupied_cells, p.hull_fraction
            );
        }
        let report = solver.solve().unwrap();
        println!(
            "demo VR passed={} gates={:?}",
            report.passed, report.failed_gates
        );
        assert!(report.passed, "{:?}", report.failed_gates);
    }

    #[test]
    fn demo_loop_preserves_bones_and_stands_still() {
        use Joint::*;
        // All constant-length segments constrained by body_anchored, plus feet.
        let bones = [
            (LeftShoulder, LeftElbow),
            (RightShoulder, RightElbow),
            (LeftElbow, LeftWrist),
            (RightElbow, RightWrist),
            (LeftHip, LeftKnee),
            (RightHip, RightKnee),
            (LeftKnee, LeftAnkle),
            (RightKnee, RightAnkle),
            (LeftShoulder, LeftHip),
            (RightShoulder, RightHip),
            (LeftShoulder, RightShoulder),
            (LeftHip, RightHip),
            (LeftAnkle, LeftHeel),
            (RightAnkle, RightHeel),
            (LeftAnkle, LeftBigToe),
            (RightAnkle, RightBigToe),
            (LeftAnkle, LeftSmallToe),
            (RightAnkle, RightSmallToe),
            (LeftAnkle, LeftFootTip),
            (RightAnkle, RightFootTip),
        ];
        let rest = truth(HostTime(0));
        let length = |pose: &GroundTruth, a: Joint, b: Joint| {
            (pose.joints[a.index()] - pose.joints[b.index()]).norm()
        };
        let mut wrist_min = [Vec3::repeat(f64::INFINITY); 2];
        let mut wrist_max = [Vec3::repeat(f64::NEG_INFINITY); 2];
        for frame in 0..=1440 {
            let t = frame as f64 / 60.0;
            let pose = truth(HostTime::from_secs_f64(t));
            for (a, b) in bones {
                let error = (length(&pose, a, b) - length(&rest, a, b)).abs();
                assert!(error <= 0.001, "{a:?}-{b:?} at {t}: {error} m");
            }
            if t <= 3.0 || t == 24.0 {
                for joint in Joint::ALL {
                    // The body stands still while the face demonstrates head
                    // rotation about the stable ear midpoint.
                    if [Nose, LeftEye, RightEye, LeftEar, RightEar].contains(&joint) {
                        continue;
                    }
                    assert!(
                        (pose.joints[joint.index()] - rest.joints[joint.index()]).norm() < 1e-10
                    );
                }
                let ears = |p: &GroundTruth| {
                    (p.joints[LeftEar.index()] + p.joints[RightEar.index()]) * 0.5
                };
                assert!((ears(&pose) - ears(&rest)).norm() < 1e-10);
                assert_eq!(pose.contact, [true; 2]);
            }
            for (i, j) in [LeftWrist, RightWrist].into_iter().enumerate() {
                wrist_min[i] = wrist_min[i].inf(&pose.joints[j.index()]);
                wrist_max[i] = wrist_max[i].sup(&pose.joints[j.index()]);
            }
        }
        for i in 0..2 {
            assert!((wrist_max[i] - wrist_min[i]).min() > 0.20);
        }
        for boundary in [3.0, 24.0] {
            let before = truth(HostTime::from_secs_f64(boundary - 1e-5));
            let after = truth(HostTime::from_secs_f64(boundary + 1e-5));
            for (a, b) in before.joints.iter().zip(after.joints) {
                assert!((a - b).norm() < 0.001, "loop discontinuity at {boundary}");
            }
        }
    }

    #[test]
    #[ignore = "35-second demo streams; run explicitly in release"]
    fn demo_body_calibration_passes() {
        let cameras = cameras().unwrap();
        // Collection can begin at any point in the loop, including just after
        // the initial standing interval. No known intrinsics or truth priors.
        for start_s in [0.0, 5.0, 12.0, 20.0] {
            let mut solver =
                BodyAnchoredCalibration::new(BodyAnchoredConfig::default(), Some(1.74)).unwrap();
            let mut observers = [Observer::new(11), Observer::new(12), Observer::new(13)];
            for c in &cameras {
                solver
                    .add_camera(
                        c.key,
                        c.model.intrinsics.size.width,
                        c.model.intrinsics.size.height,
                        None,
                    )
                    .unwrap();
            }
            for frame in 0..1050 {
                let time = HostTime::from_secs_f64(start_s + frame as f64 / 30.0);
                for (i, c) in cameras.iter().enumerate() {
                    let mut obs = observers[i].observe(c, &truth(time), frame).observation;
                    if (frame + i as u64).is_multiple_of(37)
                        && let Some(j) = obs.joints.first_mut()
                    {
                        j.score = 0.2;
                    }
                    let points: Vec<_> = obs
                        .joints
                        .iter()
                        .map(|j| (j.joint, j.u as f64, j.v as f64, j.score))
                        .collect();
                    solver.push_keypoints(c.key, time, &points).unwrap();
                }
            }
            let begin = Instant::now();
            let report = solver.solve().unwrap();
            println!(
                "demo start={start_s}s solve={:.3}s passed={} gates={:?} optimization={:?} world={:?}",
                begin.elapsed().as_secs_f64(),
                report.passed,
                report.failed_gates,
                report.optimization,
                report.world
            );
            assert!(report.passed, "start={start_s}: {:?}", report.failed_gates);
            assert_eq!(report.cameras.len(), 3);
        }
    }
}
