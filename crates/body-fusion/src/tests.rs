use super::*;
use mocap_core::{
    CameraEpoch, DeviceId, Distortion, Extrinsics, ImageSize, Intrinsics, Observation2D, Point3,
    Pose3, Quat, TimestampKind, TrackerRole,
};
use nalgebra::{Matrix3, Rotation3, Vector2};
use std::time::Instant;

thread_local! {
    static COUNT_ALLOCATIONS: std::cell::Cell<bool> = const {std::cell::Cell::new(false)};
    static ALLOCATIONS: std::cell::Cell<usize> = const {std::cell::Cell::new(0)};
}
struct TestAllocator;
fn count_allocation() {
    if COUNT_ALLOCATIONS.try_with(|v| v.get()).unwrap_or(false) {
        let _ = ALLOCATIONS.try_with(|v| v.set(v.get() + 1));
    }
}
// Test-only, thread-local instrumentation leaves parallel tests out of this count.
unsafe impl std::alloc::GlobalAlloc for TestAllocator {
    unsafe fn alloc(&self, layout: std::alloc::Layout) -> *mut u8 {
        count_allocation();
        unsafe { std::alloc::System.alloc(layout) }
    }
    unsafe fn alloc_zeroed(&self, layout: std::alloc::Layout) -> *mut u8 {
        count_allocation();
        unsafe { std::alloc::System.alloc_zeroed(layout) }
    }
    unsafe fn realloc(&self, p: *mut u8, layout: std::alloc::Layout, size: usize) -> *mut u8 {
        count_allocation();
        unsafe { std::alloc::System.realloc(p, layout, size) }
    }
    unsafe fn dealloc(&self, p: *mut u8, layout: std::alloc::Layout) {
        unsafe { std::alloc::System.dealloc(p, layout) }
    }
}
#[global_allocator]
static TEST_ALLOCATOR: TestAllocator = TestAllocator;

fn key(index: usize) -> CameraKey {
    CameraKey {
        device: DeviceId::LOCAL,
        index: index as u32,
    }
}
fn camera(index: usize) -> CameraModel {
    let centers = [
        Vec3::new(-2.0, 1.7, -3.0),
        Vec3::new(2.0, 1.5, -3.0),
        Vec3::new(-2.5, 1.6, 2.0),
        Vec3::new(2.5, 1.8, 2.0),
    ];
    let center = centers[index % 4];
    let forward = (Vec3::new(0.0, 0.9, 0.0) - center).normalize();
    let right = forward.cross(&Vec3::y()).normalize();
    let down = forward.cross(&right);
    let rotation =
        Quat::from_rotation_matrix(&Rotation3::from_matrix_unchecked(Matrix3::from_rows(&[
            right.transpose(),
            down.transpose(),
            forward.transpose(),
        ])));
    CameraModel {
        intrinsics: Intrinsics {
            size: ImageSize {
                width: 1280,
                height: 720,
            },
            fx: 850.0,
            fy: 855.0,
            cx: 640.0,
            cy: 360.0,
            distortion: Distortion {
                k1: -0.035,
                k2: 0.003,
                p1: 0.0003,
                p2: -0.0002,
                k3: 0.0,
            },
            revision: 1,
        },
        extrinsics: Extrinsics {
            rotation,
            translation: -(rotation * center),
        },
    }
}

fn skeleton(t: f64, yaw: f64, lift: f64, collinear: bool) -> [Vec3; JOINT_COUNT] {
    let mut joints = [Vec3::zeros(); JOINT_COUNT];
    let shift = Vec3::new(0.12 * t.sin(), 0.0, 0.06 * (t * 0.7).sin());
    for joint in Joint::ALL {
        let x = if joint == joint.mirrored() {
            0.0
        } else if joint.index() < joint.mirrored().index() {
            -0.16
        } else {
            0.16
        };
        let y = match joint {
            Joint::Nose | Joint::LeftEye | Joint::RightEye | Joint::LeftEar | Joint::RightEar => {
                1.7
            }
            Joint::LeftShoulder | Joint::RightShoulder => 1.4,
            Joint::LeftElbow | Joint::RightElbow => 1.15,
            Joint::LeftWrist | Joint::RightWrist => 0.95,
            Joint::LeftHip | Joint::RightHip => 0.92,
            Joint::LeftKnee | Joint::RightKnee => 0.5,
            Joint::LeftAnkle | Joint::RightAnkle => 0.09,
            _ => 0.025,
        };
        joints[joint.index()] = Vec3::new(x, y, 0.0) + shift;
    }
    let rotation = Quat::from_axis_angle(&Vec3::y_axis(), yaw);
    for side in 0..2 {
        let ids = if side == 0 {
            [
                Joint::LeftHeel,
                Joint::LeftBigToe,
                Joint::LeftSmallToe,
                Joint::LeftFootTip,
            ]
        } else {
            [
                Joint::RightHeel,
                Joint::RightBigToe,
                Joint::RightSmallToe,
                Joint::RightFootTip,
            ]
        };
        let center = Vec3::new(if side == 0 { -0.16 } else { 0.16 }, 0.025 + lift, 0.0) + shift;
        let width = if collinear {
            0.0
        } else if side == 0 {
            0.04
        } else {
            -0.04
        };
        let points = [
            Vec3::new(0.0, 0.0, 0.075),
            Vec3::new(width, 0.0, -0.14),
            Vec3::new(-width, 0.0, -0.12),
            Vec3::new(0.0, 0.0, -0.15),
        ];
        for i in 0..4 {
            joints[ids[i].index()] = center + rotation * points[i];
        }
        joints[if side == 0 {
            Joint::LeftAnkle
        } else {
            Joint::RightAnkle
        }
        .index()]
        .y += lift;
        // Bend the knee in the sagittal plane while preserving segment lengths on lift.
        if lift > 0.0 {
            let knee = if side == 0 {
                Joint::LeftKnee
            } else {
                Joint::RightKnee
            };
            let distance = 0.83 - lift;
            let knee_height =
                (distance * distance + 0.41_f64.powi(2) - 0.42_f64.powi(2)) / (2.0 * distance);
            joints[knee.index()].y = shift.y + 0.09 + lift + knee_height;
            joints[knee.index()].z =
                shift.z - (0.41_f64.powi(2) - knee_height.powi(2)).max(0.0).sqrt();
        }
    }
    joints
}

fn observation(
    index: usize,
    frame: u64,
    time: f64,
    joints: &[Vec3; JOINT_COUNT],
    noise: f64,
) -> Pose2DObservation {
    let c = camera(index);
    let detections = Joint::ALL
        .iter()
        .map(|&joint| {
            let pixel = c
                .project(&Point3::from(joints[joint.index()]))
                .expect("synthetic point in front");
            let phase =
                (frame as f64 * 1.37 + joint.index() as f64 * 0.81 + index as f64 * 1.73).sin();
            Observation2D {
                joint,
                u: (pixel.x + noise * phase) as f32,
                v: (pixel.y + noise * (phase * 3.0).cos()) as f32,
                score: 0.95,
                visibility: Some(1.0),
            }
        })
        .collect();
    Pose2DObservation {
        details: Vec::new(),
        camera: key(index),
        epoch: CameraEpoch(1),
        sequence: frame,
        model_id: "synthetic-v1".into(),
        intrinsics_revision: 1,
        image_size: c.intrinsics.size,
        frame_time: HostTime::from_secs_f64(time),
        frame_time_uncertainty_ns: 500_000,
        timestamp_kind: TimestampKind::Sensor,
        received_at: HostTime::from_secs_f64(time + 0.01),
        joints: detections,
    }
}
fn engine(n: usize) -> BodyFusion {
    let mut engine = BodyFusion::new(FusionConfig::default());
    for i in 0..n {
        assert!(engine.set_camera(key(i), camera(i), 1.0));
    }
    engine
}
fn feed(
    engine: &mut BodyFusion,
    n: usize,
    frame: u64,
    t: f64,
    joints: &[Vec3; JOINT_COUNT],
    noise: f64,
) -> FusionOutput {
    for i in 0..n {
        assert!(engine.push_observation(observation(i, frame, t, joints, noise)));
    }
    engine.step(HostTime::from_secs_f64(t))
}
fn tracker(output: &FusionOutput, role: TrackerRole) -> &TrackerPose {
    output
        .trackers
        .iter()
        .find(|t| t.role == role)
        .expect("tracker slot")
}

#[test]
fn detail_path_preserves_body_and_allocates_nothing_after_setup() {
    use mocap_core::{DetailObservation2D, DetailPoint, HeadSource};
    let mut detailed = engine(4);
    let mut plain = engine(4);
    let mut body = skeleton(0.0, 0.0, 0.0, false);
    let q = Quat::from_euler_angles(0.15, 0.5, -0.1);
    let origin = Vec3::new(0.0, 1.62, 0.0);
    for (i, joint) in [
        Joint::Nose,
        Joint::LeftEye,
        Joint::RightEye,
        Joint::LeftEar,
        Joint::RightEar,
    ]
    .into_iter()
    .enumerate()
    {
        body[joint.index()] = origin + q * Vec3::from(head::FACE[i + 9]);
    }
    let mut output = FusionOutput::default();
    for frame in 0..30 {
        let t = frame as f64 / 60.0;
        for c in 0..4 {
            let mut obs = observation(c, frame, t, &body, 0.0);
            assert!(plain.push_observation(obs.clone()));
            obs.details = (0..9)
                .map(|i| {
                    let pixel = camera(c)
                        .project(&Point3::from(origin + q * Vec3::from(head::FACE[i])))
                        .unwrap();
                    DetailObservation2D {
                        point: DetailPoint::from_index(42 + i).unwrap(),
                        u: pixel.x as f32,
                        v: pixel.y as f32,
                        score: 0.95,
                    }
                })
                .collect();
            // Both complete hands exercise triangulation and the bone prior hot path.
            for side in mocap_core::HandSide::BOTH {
                let wrist = body[if side.index() == 0 {
                    Joint::LeftWrist.index()
                } else {
                    Joint::RightWrist.index()
                }];
                for i in 0..21 {
                    let point =
                        wrist + Vec3::new((i % 4) as f64 * 0.015, -((i / 4) as f64) * 0.018, 0.0);
                    let pixel = camera(c).project(&Point3::from(point)).unwrap();
                    obs.details.push(DetailObservation2D {
                        point: DetailPoint::hand(side, i).unwrap(),
                        u: pixel.x as f32,
                        v: pixel.y as f32,
                        score: 0.95,
                    });
                }
            }
            assert!(detailed.push_observation(obs));
        }
        ALLOCATIONS.set(0);
        COUNT_ALLOCATIONS.set(frame > 0);
        detailed.step_into(HostTime::from_secs_f64(t), &mut output);
        COUNT_ALLOCATIONS.set(false);
        assert_eq!(ALLOCATIONS.get(), 0, "new detail observations allocate");
        let base = plain.step(HostTime::from_secs_f64(t));
        assert_eq!(output.trackers, base.trackers);
        for (a, b) in output.joints.iter().zip(base.joints) {
            assert_eq!(a.position, b.position);
            assert_eq!(a.mode, b.mode);
        }
    }
    assert_eq!(output.head.unwrap().source, HeadSource::Face);
    assert!(output.head.unwrap().rotation.angle_to(&q) < 0.02);
    assert!(output.hands.iter().all(Option::is_some));
    ALLOCATIONS.with(|v| v.set(0));
    COUNT_ALLOCATIONS.with(|v| v.set(true));
    detailed.step_into(HostTime::from_secs_f64(29.0 / 60.0), &mut output);
    COUNT_ALLOCATIONS.with(|v| v.set(false));
    assert_eq!(ALLOCATIONS.with(|v| v.get()), 0);
}

#[test]
fn details_reject_nonfinite_duplicate_stale_and_recalibrated_frames() {
    use mocap_core::{DetailObservation2D, DetailPoint};
    let mut fusion = engine(1);
    let body = skeleton(0.0, 0.0, 0.0, false);
    let mut obs = observation(0, 2, 0.2, &body, 0.0);
    obs.details = vec![DetailObservation2D {
        point: DetailPoint::NOSE_TIP,
        u: f32::NAN,
        v: 1.0,
        score: 1.0,
    }];
    assert!(fusion.push_observation(obs.clone()));
    assert!(fusion.cameras[0].details.points.iter().all(Option::is_none));
    obs.sequence = 3;
    obs.frame_time = HostTime::from_secs_f64(0.3);
    obs.details[0].u = 640.0;
    assert!(fusion.push_observation(obs.clone()));
    assert!(fusion.cameras[0].details.points[49].is_some());
    assert!(!fusion.push_observation(obs));
    assert!(fusion.push_observation(observation(0, 1, 0.1, &body, 0.0)));
    assert_eq!(
        fusion.cameras[0].details.time,
        Some(HostTime::from_secs_f64(0.3))
    );
    fusion.set_camera(key(0), camera(0), 1.0);
    assert!(fusion.cameras[0].details.time.is_none());
}

#[test]
fn delayed_camera_join_recovers_from_weak_monocular_depth() {
    let mut e = engine(0);
    e.step(HostTime(0));
    assert!(e.set_camera_epoch(key(0), camera(0), 1.0, CameraEpoch(1)));
    let truth = skeleton(0.0, 0.0, 0.0, false);
    // Hidden soles leave only the explicitly weak default depth for initialization.
    for frame in 1..=10 {
        let t = frame as f64 / 30.0;
        let mut obs = observation(0, frame, t, &truth, 0.0);
        obs.joints.retain(|j| !is_sole_joint(j.joint));
        assert!(e.push_observation(obs));
        e.step(HostTime::from_secs_f64(t));
    }
    let prior = e.step(HostTime::from_secs_f64(10.0 / 30.0));
    let hip = prior.joints[Joint::LeftHip.index()];
    assert_eq!(hip.mode, TrackingMode::Monocular);
    assert!((hip.position.expect("monocular hip") - truth[Joint::LeftHip.index()]).norm() > 0.5);

    assert!(e.set_camera_epoch(key(1), camera(1), 1.0, CameraEpoch(1)));
    let mut output = FusionOutput::default();
    for frame in 11..=40 {
        output = feed(&mut e, 2, frame, frame as f64 / 30.0, &truth, 0.0);
    }
    let hip = output.joints[Joint::LeftHip.index()];
    assert_eq!(hip.mode, TrackingMode::MultiView);
    assert!((hip.position.expect("stereo hip") - truth[Joint::LeftHip.index()]).norm() < 0.01);
}

#[test]
fn noisy_moving_skeleton_two_and_four_cameras() {
    for n in [2, 4] {
        let mut e = engine(n);
        for frame in 0..120 {
            let t = frame as f64 / 60.0;
            let truth = skeleton(t, 0.1, 0.15, false);
            let out = feed(&mut e, n, frame, t, &truth, 0.45);
            for joint in Joint::ALL {
                let p = out.joints[joint.index()].position.expect("tracked joint");
                assert!(
                    (p - truth[joint.index()]).norm() < 0.035,
                    "{n} cameras {joint:?} error {}",
                    (p - truth[joint.index()]).norm()
                );
            }
            assert_eq!(
                out.joints[Joint::LeftHip.index()].mode,
                TrackingMode::MultiView
            );
        }
    }
}

#[test]
fn gross_outlier_rejected_even_at_initialization() {
    let mut e = engine(4);
    let truth = skeleton(0.0, 0.0, 0.0, false);
    for i in 0..4 {
        let mut obs = observation(i, 0, 0.0, &truth, 0.25);
        if i == 3 {
            for j in &mut obs.joints {
                j.u += 160.0;
                j.v -= 90.0;
            }
        }
        assert!(e.push_observation(obs));
    }
    let out = e.step(HostTime(0));
    assert!(out.stats.rejected_views >= JOINT_COUNT as u64);
    for j in &out.joints {
        assert!((j.position.expect("robust joint") - truth[j.joint.index()]).norm() < 0.02);
    }
}

#[test]
fn swapped_legs_are_repaired_per_camera() {
    let mut e = engine(2);
    let truth = skeleton(0.0, 0.0, 0.0, false);
    feed(&mut e, 2, 0, 0.0, &truth, 0.0);
    let mut obs = observation(0, 1, 1.0 / 60.0, &truth, 0.0);
    for detection in &mut obs.joints {
        if detection.joint.index() >= Joint::LeftHip.index() {
            detection.joint = detection.joint.mirrored();
        }
    }
    assert!(e.push_observation(obs));
    assert!(e.push_observation(observation(1, 1, 1.0 / 60.0, &truth, 0.0)));
    let out = e.step(HostTime::from_secs_f64(1.0 / 60.0));
    assert_eq!(out.stats.swapped_frames, 1);
    assert!(
        (out.joints[Joint::LeftAnkle.index()]
            .position
            .expect("ankle")
            - truth[Joint::LeftAnkle.index()])
        .norm()
            < 0.005
    );
}

#[test]
fn dropout_degrades_then_loses_and_prediction_stops() {
    let mut e = engine(2);
    for frame in 0..30 {
        let t = frame as f64 / 60.0;
        feed(&mut e, 2, frame, t, &skeleton(t, 0.0, 0.0, false), 0.0);
    }
    let last = 29.0 / 60.0;
    let a = e.step(HostTime::from_secs_f64(last + 0.04));
    let b = e.step(HostTime::from_secs_f64(last + 0.12));
    assert_eq!(b.joints[11].quality, TrackingQuality::Degraded);
    assert_eq!(b.joints[11].mode, TrackingMode::Predicted);
    assert!(
        (a.joints[11].position.expect("held") - b.joints[11].position.expect("held")).norm() < 1e-6
    );
    let lost = e.step(HostTime::from_secs_f64(last + 0.31));
    assert!(
        lost.joints
            .iter()
            .all(|j| j.quality == TrackingQuality::Lost && j.position.is_none())
    );
    assert!(
        lost.trackers
            .iter()
            .all(|t| t.quality == TrackingQuality::Lost)
    );
    assert_eq!(lost.stats.contacts, [false; 2]);
    let resumed = feed(
        &mut e,
        2,
        31,
        last + 0.4,
        &skeleton(last + 0.4, 0.0, 0.0, false),
        0.0,
    );
    assert_eq!(resumed.joints[11].quality, TrackingQuality::Good);
}

#[test]
fn contact_anchors_horizontal_motion_and_releases_on_lift() {
    let mut e = engine(4);
    let mut free = engine(4);
    free.config.contact.enter_duration_s = 100.0;
    let mut anchored = Vec::new();
    let mut unanchored = Vec::new();
    for frame in 0..180 {
        let t = frame as f64 / 60.0;
        let mut truth = skeleton(0.0, 0.0, 0.0, false);
        // Small slow drift, representing triangulation/calibration noise in a static stance.
        for p in &mut truth {
            p.x += 0.01 * (t * 2.0).sin();
        }
        let out = feed(&mut e, 4, frame, t, &truth, 0.2);
        let no_anchor = feed(&mut free, 4, frame, t, &truth, 0.2);
        if frame > 30 {
            assert_eq!(out.stats.contacts, [true; 2]);
            anchored.push(tracker(&out, TrackerRole::LeftFoot).pose.position.x);
            unanchored.push(tracker(&no_anchor, TrackerRole::LeftFoot).pose.position.x);
        }
    }
    let span = |v: &[f64]| {
        v.iter().copied().fold(f64::NEG_INFINITY, f64::max)
            - v.iter().copied().fold(f64::INFINITY, f64::min)
    };
    assert!(span(&anchored) < span(&unanchored) * 0.1);
    let lifted = feed(&mut e, 4, 181, 3.01, &skeleton(0.0, 0.0, 0.3, false), 0.0);
    assert_eq!(lifted.stats.contacts, [false; 2]);
    assert!(tracker(&lifted, TrackerRole::LeftFoot).pose.position.y > 0.12);
}

#[test]
fn foot_yaw_and_collinear_rotation_quality() {
    let mut e = engine(4);
    for frame in 0..40 {
        let truth = skeleton(0.0, 0.6, 0.0, false);
        let out = feed(&mut e, 4, frame, frame as f64 / 60.0, &truth, 0.1);
        let foot = tracker(&out, TrackerRole::LeftFoot);
        let expected = Quat::from_axis_angle(&Vec3::y_axis(), 0.6) * -Vec3::z();
        assert!((foot.pose.rotation * -Vec3::z()).dot(&expected) > 0.995);
        assert_eq!(
            foot.rotation_quality,
            if frame < 18 {
                TrackingQuality::Lost
            } else {
                TrackingQuality::Good
            }
        );
    }
    for frame in 40..100 {
        feed(
            &mut e,
            4,
            frame,
            frame as f64 / 60.0,
            &skeleton(0.0, 0.6, 0.0, true),
            0.0,
        );
    }
    let out = e.step(HostTime::from_secs_f64(99.0 / 60.0));
    let foot = tracker(&out, TrackerRole::LeftFoot);
    assert_eq!(foot.rotation_quality, TrackingQuality::Degraded);
    assert!(foot.pose.rotation.coords.iter().all(|v| v.is_finite()));
}

#[test]
fn camera_join_leave_preserves_estimates_and_rejects_bad_join() {
    let mut e = engine(2);
    let truth = skeleton(0.0, 0.0, 0.0, false);
    let mut out = feed(&mut e, 2, 0, 0.0, &truth, 0.1);
    for frame in 1..30 {
        out = feed(&mut e, 2, frame, frame as f64 / 60.0, &truth, 0.1);
    }
    let before = out.joints[11].position.expect("hip");
    assert!(e.set_camera(key(2), camera(2), 1.0));
    assert!(e.set_camera(key(3), camera(3), 1.0));
    for i in 0..4 {
        let mut obs = observation(i, 30, 0.5, &truth, 0.1);
        if i == 3 {
            for j in &mut obs.joints {
                j.u += 120.0;
            }
        }
        e.push_observation(obs);
    }
    out = e.step(HostTime::from_secs_f64(0.5));
    assert!(out.stats.rejected_views > 0);
    assert!((out.joints[11].position.expect("hip") - before).norm() < 0.005);
    e.remove_camera(key(0));
    e.remove_camera(key(3));
    for i in [1, 2] {
        e.push_observation(observation(i, 31, 0.52, &truth, 0.1));
    }
    out = e.step(HostTime::from_secs_f64(0.52));
    assert!((out.joints[11].position.expect("hip") - before).norm() < 0.005);
    assert_eq!(out.joints[11].quality, TrackingQuality::Good);
}

#[test]
fn buffer_interpolates_limits_gap_and_penalizes_fast_motion() {
    let truth = skeleton(0.0, 0.0, 0.0, false);
    let mut b = ObservationBuffer::new(BufferConfig::default());
    let a = observation(0, 0, 0.0, &truth, 0.0);
    let mut z = observation(0, 1, 0.04, &truth, 0.0);
    z.joints[0].u += 10.0;
    assert!(b.push(z));
    assert!(b.push(a.clone()));
    assert!(!b.push(a.clone()));
    let mid = b
        .estimate(HostTime::from_secs_f64(0.02), Joint::Nose, 0.0)
        .expect("bracket");
    assert!(mid.interpolated);
    assert!((mid.pixel.x - f64::from(a.joints[0].u) - 5.0).abs() < 1e-4);
    let slow = b
        .estimate(HostTime::from_secs_f64(0.06), Joint::Nose, 0.0)
        .expect("nearest");
    let fast = b
        .estimate(HostTime::from_secs_f64(0.06), Joint::Nose, 3.0)
        .expect("motion reduced");
    assert!(fast.score < slow.score);
    assert!(
        b.estimate(HostTime::from_secs_f64(0.07), Joint::Nose, 5.0)
            .is_none()
    );
    assert!(
        b.estimate(HostTime::from_secs_f64(0.13), Joint::Nose, 0.0)
            .is_none()
    );
    assert!(b.push(observation(0, 2, 0.2, &truth, 0.0)));
    assert!(
        !b.estimate(HostTime::from_secs_f64(0.09), Joint::Nose, 0.0)
            .expect("nearest wide gap")
            .interpolated
    );
    for frame in 3..200 {
        b.push(observation(
            0,
            frame,
            0.2 + frame as f64 / 1000.0,
            &truth,
            0.0,
        ));
    }
    assert!(b.len() <= 64);
    let mut old_epoch = observation(0, 300, 0.5, &truth, 0.0);
    old_epoch.epoch = CameraEpoch(0);
    assert!(!b.push(old_epoch));
}

#[test]
fn monocular_and_soft_vr_never_revive_lost_joints() {
    let truth = skeleton(0.0, 0.0, 0.0, false);
    let mut e = engine(1);
    let out = feed(&mut e, 1, 0, 0.0, &truth, 0.0);
    assert!(
        out.joints
            .iter()
            .all(|j| j.mode == TrackingMode::Monocular && j.quality == TrackingQuality::Degraded)
    );
    let mut e = engine(2);
    let offset = e.config.head_joint_offset;
    e.push_vr(VrPoseSample {
        device: VrDevice::Head,
        pose: Pose3 {
            position: truth[0] + Vec3::new(0.05, 0.0, 0.0) - offset,
            rotation: Quat::identity(),
        },
        received_at: HostTime(0),
    });
    let out = feed(&mut e, 2, 0, 0.0, &truth, 0.0);
    let delta = out.joints[0].position.expect("head") - truth[0];
    assert!(delta.x > 0.003 && delta.x < 0.01);
    e.push_vr(VrPoseSample {
        device: VrDevice::Head,
        pose: Pose3::identity(),
        received_at: HostTime::from_secs_f64(0.4),
    });
    let lost = e.step(HostTime::from_secs_f64(0.4));
    assert_eq!(lost.joints[0].quality, TrackingQuality::Lost);
}

#[test]
fn bias_hook_and_invalid_inputs() {
    let mut e = engine(2);
    let truth = skeleton(0.0, 0.0, 0.0, false);
    let bias = ModelBias {
        pixel_offsets: [Vector2::new(20.0, -10.0); JOINT_COUNT],
        ..ModelBias::default()
    };
    e.set_model_bias("synthetic-v1".into(), bias);
    for i in 0..2 {
        let mut obs = observation(i, 0, 0.0, &truth, 0.0);
        for j in &mut obs.joints {
            j.u += 20.0;
            j.v -= 10.0;
        }
        assert!(e.push_observation(obs));
    }
    let out = e.step(HostTime(0));
    assert!((out.joints[11].position.expect("hip") - truth[11]).norm() < 0.001);
    let mut bad = observation(0, 1, 0.02, &truth, 0.0);
    bad.intrinsics_revision = 9;
    assert!(!e.push_observation(bad));
    let mut bad_cam = camera(0);
    bad_cam.intrinsics.fx = f64::NAN;
    assert!(!e.set_camera(key(0), bad_cam, 1.0));
    assert!(!e.set_camera(key(0), camera(0), -1.0));
}

#[test]
fn running_bone_lengths_ignore_implausible_outlier() {
    let mut e = engine(4);
    let truth = skeleton(0.0, 0.0, 0.0, false);
    for frame in 0..20 {
        feed(&mut e, 4, frame, frame as f64 / 60.0, &truth, 0.0);
    }
    let lengths = e.bone_lengths();
    assert!((lengths.thigh[0].expect("learned thigh") - 0.42).abs() < 0.005);
    assert!((lengths.shank[0].expect("learned shank") - 0.41).abs() < 0.005);
    assert!(lengths.foot[0].expect("learned foot") > 0.20);
    let mut bad = truth;
    bad[Joint::LeftAnkle.index()].x += 0.8;
    let out = feed(&mut e, 4, 21, 0.35, &bad, 0.0);
    let current =
        (out.joints[15].position.expect("ankle") - out.joints[13].position.expect("knee")).norm();
    assert!(current < (bad[15] - bad[13]).norm());
    assert_eq!(e.bone_lengths().shank, lengths.shank);
}

#[test]
#[ignore = "wall-clock benchmark; run once in release mode on the target machine"]
fn timing_four_cameras() {
    let mut e = engine(4);
    let mut out = FusionOutput::default();
    let mut timings = Vec::with_capacity(2000);
    for frame in 0..2100 {
        let t = frame as f64 / 60.0;
        let truth = skeleton(t, t * 0.1, 0.0, false);
        for i in 0..4 {
            e.push_observation(observation(i, frame, t, &truth, 0.4));
        }
        let start = Instant::now();
        e.step_into(HostTime::from_secs_f64(t), &mut out);
        let elapsed = start.elapsed();
        if frame >= 100 {
            timings.push(elapsed.as_secs_f64() * 1000.0);
        }
        std::hint::black_box(&out);
    }
    timings.sort_unstable_by(f64::total_cmp);
    let p95 = timings[(timings.len() * 95 / 100) - 1];
    println!(
        "fusion step: 4 cameras / 1 person / 25 joints / {} samples; p95={p95:.4} ms",
        timings.len()
    );
    assert!(
        p95 <= 0.5,
        "synthetic release p95 exceeds target: {p95:.4} ms"
    );
}

#[test]
fn collinear_foot_preserves_previous_roll() {
    let mut e = engine(4);
    e.config.floor_y = -1.0;
    let yaw = Quat::from_axis_angle(&Vec3::y_axis(), 0.4);
    let tilted = yaw * Quat::from_axis_angle(&Vec3::z_axis(), 0.35);
    let mut truth = skeleton(0.0, 0.4, 0.0, false);
    for leg in [
        [
            Joint::LeftHeel,
            Joint::LeftBigToe,
            Joint::LeftSmallToe,
            Joint::LeftFootTip,
        ],
        [
            Joint::RightHeel,
            Joint::RightBigToe,
            Joint::RightSmallToe,
            Joint::RightFootTip,
        ],
    ] {
        let center = Vec3::new(
            if leg[0] == Joint::LeftHeel {
                -0.16
            } else {
                0.16
            },
            0.025,
            0.0,
        );
        for j in leg {
            truth[j.index()] = center + tilted * (yaw.inverse() * (truth[j.index()] - center));
        }
    }
    let mut out = FusionOutput::default();
    for frame in 0..30 {
        out = feed(&mut e, 4, frame, frame as f64 / 60.0, &truth, 0.0);
    }
    let before = tracker(&out, TrackerRole::LeftFoot).pose.rotation;
    assert!(before.angle_to(&tilted) < 0.001);
    for frame in 30..100 {
        out = feed(
            &mut e,
            4,
            frame,
            frame as f64 / 60.0,
            &skeleton(0.0, 0.4, 0.0, true),
            0.0,
        );
    }
    let foot = tracker(&out, TrackerRole::LeftFoot);
    assert_eq!(foot.rotation_quality, TrackingQuality::Degraded);
    assert!(foot.pose.rotation.angle_to(&before) < 0.001);
}

#[test]
fn near_parallel_rays_lower_quality_and_view_count_is_capped() {
    let truth = skeleton(0.0, 0.0, 0.0, false);
    let mut e = BodyFusion::new(FusionConfig::default());
    for i in 0..2 {
        let mut cam = camera(0);
        cam.extrinsics.translation.x += i as f64 * 0.01;
        assert!(e.set_camera(key(i), cam, 1.0));
        let mut obs = observation(i, 0, 0.0, &truth, 0.0);
        for j in &mut obs.joints {
            let pixel = cam
                .project(&Point3::from(truth[j.joint.index()]))
                .expect("project");
            j.u = pixel.x as f32;
            j.v = pixel.y as f32;
        }
        assert!(e.push_observation(obs));
    }
    let out = e.step(HostTime(0));
    assert_eq!(out.joints[11].mode, TrackingMode::MultiView);
    assert_eq!(out.joints[11].quality, TrackingQuality::Degraded);
    let mut e = engine(8);
    let out = feed(&mut e, 8, 0, 0.0, &truth, 0.0);
    assert!(out.joints.iter().all(|j| j.views <= 4));
    assert_eq!(out.joints[11].quality, TrackingQuality::Good);
}

#[test]
fn incompatible_views_do_not_fall_back_to_arbitrary_monocular_measurement() {
    let mut e = engine(2);
    let truth = skeleton(0.0, 0.0, 0.0, false);
    e.push_observation(observation(0, 0, 0.0, &truth, 0.0));
    let mut bad = observation(1, 0, 0.0, &truth, 0.0);
    for j in &mut bad.joints {
        j.v += 250.0;
    }
    e.push_observation(bad);
    let out = e.step(HostTime(0));
    assert_eq!(out.joints[11].quality, TrackingQuality::Lost);
    assert_eq!(out.joints[11].position, None);
}

#[test]
fn epochs_require_explicit_calibration_rebinding() {
    let mut e = engine(2);
    let truth = skeleton(0.0, 0.0, 0.0, false);
    feed(&mut e, 2, 0, 0.0, &truth, 0.0);
    let mut next = observation(0, 1, 0.02, &truth, 0.0);
    next.epoch = CameraEpoch(2);
    assert!(!e.push_observation(next.clone()));
    assert!(e.set_camera_epoch(key(0), camera(0), 1.0, CameraEpoch(2)));
    assert!(e.push_observation(next));
    assert!(!e.push_observation(observation(0, 2, 0.04, &truth, 0.0)));
    assert!(e.push_observation(observation(1, 1, 0.02, &truth, 0.0)));
    let out = e.step(HostTime::from_secs_f64(0.02));
    assert_eq!(out.joints[11].quality, TrackingQuality::Good);
}

#[test]
fn missing_optional_foot_tip_still_learns_lengths_and_monocular_toes_lower_tracker_quality() {
    let mut e = engine(2);
    let truth = skeleton(0.0, 0.0, 0.0, false);
    for frame in 0..30 {
        for i in 0..2 {
            let mut obs = observation(i, frame, frame as f64 / 60.0, &truth, 0.0);
            obs.joints
                .retain(|j| !matches!(j.joint, Joint::LeftFootTip | Joint::RightFootTip));
            e.push_observation(obs);
        }
        e.step(HostTime::from_secs_f64(frame as f64 / 60.0));
    }
    assert!(e.bone_lengths().foot.iter().all(Option::is_some));
    // Leave enough time that the second camera's old toes cannot contribute.
    for i in 0..2 {
        let mut obs = observation(i, 31, 0.6, &truth, 0.0);
        obs.joints
            .retain(|j| !matches!(j.joint, Joint::LeftFootTip | Joint::RightFootTip));
        if i == 1 {
            obs.joints
                .retain(|j| !matches!(j.joint, Joint::LeftBigToe | Joint::LeftSmallToe));
        }
        e.push_observation(obs);
    }
    let out = e.step(HostTime::from_secs_f64(0.6));
    assert_eq!(out.joints[17].mode, TrackingMode::Monocular);
    let foot = tracker(&out, TrackerRole::LeftFoot);
    assert_eq!(foot.mode, TrackingMode::Monocular);
    assert_eq!(foot.quality, TrackingQuality::Degraded);
}

#[test]
fn lateral_motion_and_seated_pose_release_contact() {
    let truth = skeleton(0.0, 0.0, 0.0, false);
    for seated in [false, true] {
        let mut e = engine(4);
        let mut out = FusionOutput::default();
        for frame in 0..30 {
            out = feed(&mut e, 4, frame, frame as f64 / 60.0, &truth, 0.0);
        }
        assert_eq!(out.stats.contacts, [true; 2]);
        let mut moved = truth;
        for p in &mut moved {
            p.x += if seated { 0.0 } else { 0.2 };
        }
        if seated {
            for j in [Joint::LeftHip, Joint::RightHip] {
                moved[j.index()].y = 0.35;
            }
            for j in [Joint::LeftKnee, Joint::RightKnee] {
                moved[j.index()].y = 0.18;
            }
        }
        for frame in 30..40 {
            out = feed(&mut e, 4, frame, frame as f64 / 60.0, &moved, 0.0);
        }
        assert_eq!(out.stats.contacts, [false; 2]);
    }
}

#[test]
fn pelvis_rotation_and_tracker_local_offset() {
    let rotation = Quat::from_axis_angle(&Vec3::y_axis(), 0.4);
    let mut truth = skeleton(0.0, 0.0, 0.0, false);
    for p in &mut truth {
        *p = rotation * *p;
    }
    let config = FusionConfig {
        hip_offset: Vec3::new(0.0, 0.02, 0.04),
        ..FusionConfig::default()
    };
    let offset = config.hip_offset;
    let mut e = BodyFusion::new(config);
    for i in 0..4 {
        e.set_camera(key(i), camera(i), 1.0);
    }
    let out = feed(&mut e, 4, 0, 0.0, &truth, 0.0);
    let hip = tracker(&out, TrackerRole::Hip);
    let mid = (truth[11] + truth[12]) * 0.5;
    assert!((hip.pose.position - mid - rotation * offset).norm() < 0.001);
    assert!(hip.pose.rotation.angle_to(&rotation) < 0.001);
}

#[test]
fn standing_and_right_yaw_follow_tracker_local_axes() {
    for yaw in [0.0, -std::f64::consts::FRAC_PI_2] {
        let expected = Quat::from_axis_angle(&Vec3::y_axis(), yaw);
        let mut truth = skeleton(0.0, 0.0, 0.0, false);
        assert!(truth[Joint::LeftHip.index()].x < truth[Joint::RightHip.index()].x);
        for p in &mut truth {
            *p = expected * *p;
        }
        let mut e = engine(4);
        let mut out = FusionOutput::default();
        for frame in 0..=20 {
            out = feed(&mut e, 4, frame, frame as f64 / 60.0, &truth, 0.0);
        }
        for role in [
            TrackerRole::Hip,
            TrackerRole::LeftFoot,
            TrackerRole::RightFoot,
        ] {
            let pose = tracker(&out, role);
            assert_eq!(pose.rotation_quality, TrackingQuality::Good);
            assert!(pose.pose.rotation.angle_to(&expected) < 0.001, "{role:?}");
            let forward = if yaw == 0.0 { -Vec3::z() } else { Vec3::x() };
            assert!((pose.pose.rotation * -Vec3::z() - forward).norm() < 0.001);
            assert!((pose.pose.rotation * Vec3::y() - Vec3::y()).norm() < 0.001);
        }
    }
}

#[test]
fn both_feet_on_toes_recover_pitch_and_roll() {
    for roll in [-0.2, 0.2] {
        let expected = Quat::from_axis_angle(&Vec3::y_axis(), -0.6)
            * Quat::from_axis_angle(&Vec3::x_axis(), -0.45)
            * Quat::from_axis_angle(&Vec3::z_axis(), roll);
        let mut truth = skeleton(0.0, 0.0, 0.0, false);
        for leg in [
            [
                Joint::LeftAnkle,
                Joint::LeftHeel,
                Joint::LeftBigToe,
                Joint::LeftSmallToe,
                Joint::LeftFootTip,
            ],
            [
                Joint::RightAnkle,
                Joint::RightHeel,
                Joint::RightBigToe,
                Joint::RightSmallToe,
                Joint::RightFootTip,
            ],
        ] {
            let centre = Vec3::new(truth[leg[0].index()].x, 0.025, 0.0);
            for j in &leg {
                truth[j.index()] = centre + expected * (truth[j.index()] - centre);
            }
            let lowest = leg[1..]
                .iter()
                .map(|j| truth[j.index()].y)
                .fold(f64::INFINITY, f64::min);
            for j in &leg {
                truth[j.index()].y -= lowest;
            }
            assert!(truth[leg[1].index()].y > 0.08, "heel must be raised");
        }
        let mut e = engine(4);
        let mut out = FusionOutput::default();
        for frame in 0..=20 {
            out = feed(&mut e, 4, frame, frame as f64 / 60.0, &truth, 0.0);
        }
        for role in [TrackerRole::LeftFoot, TrackerRole::RightFoot] {
            let foot = tracker(&out, role);
            assert_eq!(foot.rotation_quality, TrackingQuality::Good);
            assert!(foot.pose.rotation.angle_to(&expected) < 0.001, "{role:?}");
            assert!((foot.pose.rotation * -Vec3::z()).y < -0.4);
            assert!((foot.pose.rotation * Vec3::y()).y > 0.8);
        }
    }
}

#[test]
fn stale_or_inconsistent_vr_is_ignored() {
    let truth = skeleton(0.0, 0.0, 0.0, false);
    let mut e = engine(2);
    let device = VrPoseSample {
        device: VrDevice::LeftWrist,
        pose: Pose3 {
            position: Vec3::new(20.0, 10.0, 5.0),
            rotation: Quat::identity(),
        },
        received_at: HostTime(0),
    };
    e.push_vr(device);
    let out = feed(&mut e, 2, 0, 0.0, &truth, 0.0);
    assert_eq!(out.stats.vr_inconsistencies, 1);
    assert!((out.joints[9].position.expect("wrist") - truth[9]).norm() < 0.001);
    let out = feed(&mut e, 2, 1, 0.2, &truth, 0.0);
    assert_eq!(out.stats.vr_inconsistencies, 1);
    let bad = VrPoseSample {
        pose: Pose3 {
            position: Vec3::new(f64::NAN, 0.0, 0.0),
            rotation: Quat::identity(),
        },
        ..device
    };
    assert!(!e.push_vr(bad));
}

#[test]
fn participation_weights_preserve_history_and_detection_scores() {
    let truth = skeleton(0.0, 0.0, 0.0, false);
    let mut e = engine(4);
    for i in 0..4 {
        assert!(e.set_camera_weight(key(i), 0.0));
        assert!(e.push_observation(observation(i, 0, 0.0, &truth, 0.1)));
    }
    assert_eq!(
        e.step(HostTime(0)).joints[11].quality,
        TrackingQuality::Lost
    );
    for i in 0..4 {
        assert!(e.set_camera_weight(key(i), 0.001));
    }
    let out = e.step(HostTime::from_secs_f64(0.02));
    assert_eq!(out.joints[11].quality, TrackingQuality::Good);
    assert_eq!(out.joints[11].views, 4);
    assert!((out.joints[11].position.expect("hip") - truth[11]).norm() < 0.002);
    assert!(!e.set_camera_weight(key(0), f64::NAN));
    assert!(!e.set_camera_weight(key(0), -1.0));
    assert!(!e.set_camera_weight(key(100), 1.0));
    assert_eq!(e.camera_stats(key(0)).expect("stats").accepted_frames, 1);
    assert!(e.camera_stats(key(0)).expect("stats").contributed_views > 0);
}

#[test]
fn slow_slide_releases_contact_and_reused_frames_do_not_create_stance() {
    let mut e = engine(4);
    let mut out = FusionOutput::default();
    for tick in 0..180 {
        let t = tick as f64 / 90.0;
        if tick % 3 == 0 {
            let mut truth = skeleton(0.0, 0.0, 0.0, false);
            if t > 1.0 {
                for p in &mut truth {
                    p.x += (t - 1.0) * 0.08;
                }
            }
            for i in 0..4 {
                e.push_observation(observation(i, tick, t, &truth, 0.0));
            }
        }
        e.step_into(HostTime::from_secs_f64(t), &mut out);
        if (0.5..1.0).contains(&t) {
            assert_eq!(out.stats.contacts, [true; 2]);
        }
        if t > 1.4 {
            assert_eq!(out.stats.contacts, [false; 2]);
            assert!(
                (tracker(&out, TrackerRole::LeftFoot).pose.position.x - (-0.16 + (t - 1.0) * 0.08))
                    .abs()
                    < 0.01
            );
        }
    }
}

#[test]
fn stale_fast_velocity_does_not_block_recovery_or_promote_monocular_quality() {
    let mut e = engine(4);
    let initial = skeleton(0.0, 0.0, 0.0, false);
    for frame in 0..10 {
        let t = frame as f64 / 30.0;
        let mut truth = initial;
        for p in &mut truth {
            p.x += 4.0 * t;
        }
        feed(&mut e, 4, frame, t, &truth, 0.0);
    }
    assert!(e.filters[11].speed() > 2.0);
    e.step(HostTime::from_secs_f64(1.0));
    let mut recovered = initial;
    for p in &mut recovered {
        p.x += 0.8;
    }
    let out = feed(&mut e, 4, 11, 1.1, &recovered, 0.0);
    assert_eq!(out.joints[11].quality, TrackingQuality::Good);
    assert!((out.joints[11].position.expect("hip") - recovered[11]).norm() < 0.001);
}

#[test]
fn monocular_body_depth_prefers_floor_support_and_falls_back_to_fresh_hmd() {
    let mut e = engine(1);
    e.config.floor_y = 0.025;
    let truth = skeleton(0.0, 0.0, 0.0, false);
    e.push_observation(observation(0, 0, 0.0, &truth, 0.0));
    let hmd = VrPoseSample {
        device: VrDevice::Head,
        pose: Pose3 {
            position: Vec3::new(0.0, 1.7, 1.0),
            rotation: Quat::identity(),
        },
        received_at: HostTime(0),
    };
    let vr = [Some(hmd), None, None];
    let anchor =
        initial_depth_anchor(&e.cameras[0], HostTime(0), &vr, &e.config).expect("floor anchor");
    let toe = (truth[17] + truth[18] + truth[23]) / 3.0;
    let other_toe = (truth[20] + truth[21] + truth[24]) / 3.0;
    assert!((anchor - (truth[19] + toe + truth[22] + other_toe) * 0.25).norm() < 0.001);
    let mut hidden = observation(0, 1, 0.4, &truth, 0.0);
    hidden.joints.retain(|j| !is_sole_joint(j.joint));
    e.push_observation(hidden);
    let fresh = [
        Some(VrPoseSample {
            received_at: HostTime::from_secs_f64(0.4),
            ..hmd
        }),
        None,
        None,
    ];
    assert_eq!(
        initial_depth_anchor(
            &e.cameras[0],
            HostTime::from_secs_f64(0.4),
            &fresh,
            &e.config
        ),
        Some(hmd.pose.position + e.config.head_joint_offset)
    );
    assert!(
        initial_depth_anchor(&e.cameras[0], HostTime::from_secs_f64(0.4), &vr, &e.config).is_none()
    );
}

#[test]
fn upper_body_only_camera_completion_never_invents_legs() {
    for cameras in [1, 2] {
        let mut e = engine(cameras);
        let mut truth = skeleton(0.0, 0.0, 0.0, false);
        for (elbow, wrist) in [
            (Joint::LeftElbow, Joint::LeftWrist),
            (Joint::RightElbow, Joint::RightWrist),
        ] {
            truth[elbow.index()].y = 1.10;
            truth[wrist.index()].y = 0.84;
        }
        let mut out = FusionOutput::default();
        for frame in 0..90 {
            let t = frame as f64 / 60.0;
            e.push_vr(VrPoseSample {
                device: VrDevice::Head,
                pose: Pose3 {
                    position: truth[0] - e.config.head_joint_offset,
                    rotation: Quat::identity(),
                },
                received_at: HostTime::from_secs_f64(t),
            });
            for camera in 0..cameras {
                let mut obs = observation(camera, frame, t, &truth, 0.0);
                obs.joints.retain(|j| {
                    j.joint.index() < 11 && !matches!(j.joint, Joint::LeftElbow | Joint::RightElbow)
                });
                e.push_observation(obs);
            }
            e.step_into(HostTime::from_secs_f64(t), &mut out);
        }
        for role in [
            TrackerRole::Hip,
            TrackerRole::Chest,
            TrackerRole::LeftElbow,
            TrackerRole::RightElbow,
        ] {
            let t = tracker(&out, role);
            assert_eq!(t.quality, TrackingQuality::Degraded, "{cameras}: {role:?}");
            if role != TrackerRole::Chest || cameras == 2 {
                assert_eq!(t.mode, TrackingMode::Inferred);
            }
            let reference = match role {
                TrackerRole::Hip => (truth[11] + truth[12]) * 0.5,
                TrackerRole::Chest => (truth[5] + truth[6]) * 0.5,
                TrackerRole::LeftElbow => truth[7],
                _ => truth[8],
            };
            let tolerance = if cameras == 1 { 0.25 } else { 0.10 };
            assert!(
                (t.pose.position - reference).norm() < tolerance,
                "{cameras}: {role:?}: {:?}",
                t.pose.position - reference
            );
        }
        for role in [
            TrackerRole::LeftKnee,
            TrackerRole::RightKnee,
            TrackerRole::LeftFoot,
            TrackerRole::RightFoot,
        ] {
            assert_eq!(tracker(&out, role).quality, TrackingQuality::Lost);
        }
        assert!(out.stats.inferred_joints >= 4);
        assert_eq!(out.stats.coverage[3].lost, 2);
        assert!(
            out.joints
                .iter()
                .filter_map(|j| j.position)
                .all(|p| p.iter().all(|x| x.is_finite()))
        );
    }
}

#[test]
fn completed_step_into_does_not_allocate_after_setup() {
    let mut e = engine(4);
    let mut out = FusionOutput::default();
    let truth = skeleton(0.0, 0.0, 0.0, false);
    ALLOCATIONS.set(0);
    for frame in 0..180 {
        let time = HostTime::from_secs_f64(frame as f64 / 60.0);
        for camera in 0..4 {
            let mut obs = observation(camera, frame, time.as_secs_f64(), &truth, 0.5);
            if frame > 30 {
                obs.joints
                    .retain(|j| j.joint.index() < 11 && j.joint != Joint::LeftElbow);
            }
            e.push_observation(obs);
        }
        COUNT_ALLOCATIONS.set(true);
        e.step_into(time, &mut out);
        COUNT_ALLOCATIONS.set(false);
    }
    assert_eq!(ALLOCATIONS.get(), 0);
    assert!(out.stats.inferred_joints > 0);
}

#[test]
fn completion_configuration_is_finite_and_hard_hold_cap_is_enforced() {
    let config = FusionConfig {
        completion_hold_s: 9.0,
        tracker_acquire_s: 0.0,
        tracker_blend_s: f64::NAN,
        tracker_max_step_m: f64::INFINITY,
        completion_lengths_m: [f64::NAN; 7],
        completion_length_ratios: [f64::NAN; 2],
        completion_learning_gate: f64::NAN,
        completion_ik_slack_m: f64::INFINITY,
        ..FusionConfig::default()
    };
    let e = BodyFusion::new(config);
    assert_eq!(e.config.completion_hold_s, 0.4);
    assert_eq!(e.config.tracker_acquire_s, 0.3);
    assert_eq!(e.config.tracker_blend_s, 0.08);
    assert_eq!(e.config.tracker_max_step_m, 0.08);
    assert_eq!(
        e.config.completion_lengths_m,
        FusionConfig::default().completion_lengths_m
    );
    assert_eq!(e.config.completion_length_ratios, [0.5, 1.6]);
    assert_eq!(e.config.completion_learning_gate, 0.25);
    assert_eq!(e.config.completion_ik_slack_m, 0.02);
}

#[test]
fn learned_lengths_complete_a_hidden_knee_without_moving_the_ankle() {
    let mut e = engine(2);
    let truth = skeleton(0.0, 0.0, 0.2, false);
    for frame in 0..30 {
        feed(&mut e, 2, frame, frame as f64 / 60.0, &truth, 0.0);
    }
    let mut out = FusionOutput::default();
    for frame in 30..100 {
        let t = frame as f64 / 60.0;
        for camera in 0..2 {
            let mut obs = observation(camera, frame, t, &truth, 0.0);
            obs.joints.retain(|j| j.joint != Joint::LeftKnee);
            e.push_observation(obs);
        }
        e.step_into(HostTime::from_secs_f64(t), &mut out);
    }
    let knee = &out.joints[Joint::LeftKnee.index()];
    assert_eq!(knee.mode, TrackingMode::Inferred);
    assert_eq!(knee.views, 0);
    assert!((knee.position.expect("completed") - truth[13]).norm() < 0.01);
    assert!((out.joints[15].position.expect("measured") - truth[15]).norm() < 0.001);
    assert_eq!(
        tracker(&out, TrackerRole::LeftKnee).mode,
        TrackingMode::Inferred
    );
}

#[test]
fn tracker_acquisition_hold_and_reappearance_are_bounded() {
    let mut e = engine(2);
    let truth = skeleton(0.0, 0.0, 0.0, false);
    for frame in 0..40 {
        let out = feed(&mut e, 2, frame, frame as f64 / 60.0, &truth, 0.0);
        assert_eq!(
            tracker(&out, TrackerRole::Hip).quality == TrackingQuality::Lost,
            frame < 18
        );
    }
    // A single dropped observation is held without changing sendability.
    let out = e.step(HostTime::from_secs_f64(40.0 / 60.0));
    assert_ne!(
        tracker(&out, TrackerRole::Hip).quality,
        TrackingQuality::Lost
    );
    let last = *tracker(&out, TrackerRole::Hip);
    let out = e.step(HostTime::from_secs_f64(1.0));
    assert_eq!(
        tracker(&out, TrackerRole::Hip).quality,
        TrackingQuality::Lost
    );
    let mut moved = truth;
    for p in &mut moved {
        p.x += 0.5;
    }
    let mut previous = last.pose.position;
    for frame in 61..100 {
        let out = feed(&mut e, 2, frame, frame as f64 / 60.0, &moved, 0.0);
        let t = tracker(&out, TrackerRole::Hip);
        if frame < 79 {
            assert_eq!(t.quality, TrackingQuality::Lost);
        } else {
            assert_ne!(t.quality, TrackingQuality::Lost);
            assert!((t.pose.position - previous).norm() <= e.config.tracker_max_step_m + 1e-9);
            previous = t.pose.position;
        }
    }
    assert!((previous - (truth[11] + truth[12]) * 0.5 - Vec3::x() * 0.5).norm() < 0.03);
}
