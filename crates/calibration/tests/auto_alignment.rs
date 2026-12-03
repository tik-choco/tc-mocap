use mocap_calibration::auto_alignment::{
    AutoAlignConfig, AutoAlignError, AutoAlignGate, AutoAlignment,
};
use mocap_calibration::vr_alignment::RigidTransform;
use mocap_core::{HostTime, Joint, Point3, Pose3, Quat, Vec3, VrDevice, VrPoseSample};

const OFFSETS: [Vec3; 3] = [
    Vec3::new(0.025, -0.065, 0.075),
    Vec3::new(0.03, -0.02, 0.06),
    Vec3::new(-0.02, 0.035, 0.045),
];

#[derive(Clone, Copy, Default)]
enum Motion {
    #[default]
    Rich,
    Still,
    Planar,
    NoWristRotation,
    OneAxisRotation,
    Screw,
}

#[derive(Clone, Copy)]
struct Scenario {
    motion: Motion,
    noise: bool,
    outliers: bool,
    latency: f64,
    validation_shift: f64,
    tilt: f64,
    large_offset: bool,
    camera_scale: f64,
}

impl Default for Scenario {
    fn default() -> Self {
        Self {
            motion: Motion::Rich,
            noise: false,
            outliers: false,
            latency: 0.04,
            validation_shift: 0.0,
            tilt: 0.02,
            large_offset: false,
            camera_scale: 1.0,
        }
    }
}

fn truth(tilt: f64) -> RigidTransform {
    RigidTransform {
        rotation: Quat::from_euler_angles(tilt, 0.63, -0.01),
        translation: Vec3::new(0.6, 0.04, -0.4),
    }
}

fn motion(t: f64, mode: Motion) -> ([Vec3; 3], [Quat; 3]) {
    let t = if matches!(mode, Motion::Still) {
        0.0
    } else {
        t
    };
    let center = Vec3::new(
        0.35 * (0.71 * t).sin(),
        1.6 + 0.12 * (1.13 * t).sin(),
        0.3 * (0.93 * t).sin(),
    );
    let mut points = [
        center,
        center
            + Vec3::new(
                -0.42 + 0.15 * (1.7 * t).sin(),
                -0.28 + 0.23 * (1.31 * t).sin(),
                0.2 * (1.87 * t).sin(),
            ),
        center
            + Vec3::new(
                0.42 + 0.15 * (1.43 * t).sin(),
                -0.28 + 0.23 * (1.61 * t).sin(),
                0.2 * (2.13 * t).sin(),
            ),
    ];
    if matches!(mode, Motion::Planar) {
        for p in &mut points {
            p.z = 0.0;
        }
    }
    if matches!(mode, Motion::Screw) {
        let r = Quat::from_axis_angle(&Vec3::y_axis(), 0.7 * t);
        let center = r * Vec3::new(0.35, 1.6 + 0.025 * t, 0.0);
        points = [
            center,
            center + r * Vec3::new(-0.42, -0.28, 0.0),
            center + r * Vec3::new(0.42, -0.28, 0.0),
        ];
    }
    let rotations = std::array::from_fn(|d| {
        if matches!(mode, Motion::NoWristRotation) && d > 0 {
            return Quat::identity();
        }
        if matches!(mode, Motion::OneAxisRotation) {
            return Quat::from_axis_angle(&Vec3::y_axis(), t);
        }
        let d = d as f64;
        Quat::from_euler_angles(
            0.6 * ((1.29 + 0.2 * d) * t + 0.3 * d).sin(),
            0.85 * ((0.97 + 0.3 * d) * t).sin(),
            0.5 * ((1.67 + 0.1 * d) * t + 0.6 * d).sin(),
        )
    });
    (points, rotations)
}

fn noise(state: &mut u64) -> Vec3 {
    Vec3::from_fn(|_, _| {
        let mut sum = 0.0;
        for _ in 0..6 {
            *state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
            sum += ((*state >> 32) as u32 as f64 / f64::from(u32::MAX)) * 2.0 - 1.0;
        }
        sum * 0.015 / 2.0_f64.sqrt()
    })
}

fn feed(s: Scenario, config: AutoAlignConfig) -> AutoAlignment {
    let mut align = AutoAlignment::new(config).unwrap();
    let transform = truth(s.tilt);
    let mut offsets = OFFSETS;
    if matches!(s.motion, Motion::Screw) {
        offsets = [Vec3::zeros(); 3];
    }
    if s.large_offset {
        offsets[1] = Vec3::new(0.23, -0.06, 0.08);
    }
    for i in 0..=1800 {
        let t = i as f64 / 90.0;
        let (points, rotations) = motion(t, s.motion);
        for (d, device) in [VrDevice::Head, VrDevice::LeftWrist, VrDevice::RightWrist]
            .into_iter()
            .enumerate()
        {
            align
                .push_vr(&VrPoseSample {
                    device,
                    received_at: HostTime::from_secs_f64(t + 1.0 + s.latency),
                    pose: Pose3 {
                        position: transform.rotation * points[d] + transform.translation
                            - rotations[d] * offsets[d],
                        rotation: rotations[d],
                    },
                })
                .unwrap();
        }
    }
    let mut rng = 71231_u64;
    for i in 0..570 {
        let t = 0.5 + i as f64 / 30.0;
        let (mut points, rotations) = motion(t, s.motion);
        let shoulders = [
            points[0] + Vec3::new(-0.19, -0.28, 0.0),
            points[0] + Vec3::new(0.19, -0.28, 0.0),
        ];
        let elbows = std::array::from_fn::<_, 2, _>(|d| {
            (shoulders[d] + points[d + 1]) * 0.5 + Vec3::new(0.0, 0.0, 0.18)
        });
        if s.noise {
            for p in &mut points {
                *p += noise(&mut rng);
            }
        }
        if s.outliers && i % 37 == 0 {
            points.swap(1, 2);
        }
        if s.outliers && i % 53 == 0 {
            points[1] += Vec3::new(0.24, 0.12, -0.1);
        }
        let head_axis = transform.rotation.inverse() * rotations[0] * Vec3::new(0.085, 0.0, 0.0);
        let mut joints = vec![
            (Joint::LeftEar, Point3::from(points[0] - head_axis), 0.95),
            (Joint::RightEar, Point3::from(points[0] + head_axis), 0.95),
            (Joint::LeftShoulder, Point3::from(shoulders[0]), 0.95),
            (Joint::RightShoulder, Point3::from(shoulders[1]), 0.95),
            (Joint::LeftElbow, Point3::from(elbows[0]), 0.95),
            (Joint::RightElbow, Point3::from(elbows[1]), 0.95),
            (Joint::LeftWrist, Point3::from(points[1]), 0.95),
            (Joint::RightWrist, Point3::from(points[2]), 0.95),
        ];
        if t > 14.2 {
            for (_, p, _) in &mut joints {
                p.x += s.validation_shift;
            }
        }
        for (_, p, _) in &mut joints {
            p.coords *= s.camera_scale;
        }
        align
            .push_camera(HostTime::from_secs_f64(t + 1.0), &joints)
            .unwrap();
    }
    align
}

#[test]
fn recovers_noisy_offsets_latency_and_swap_outliers() {
    let scenario = Scenario {
        noise: true,
        outliers: true,
        ..Scenario::default()
    };
    let align = feed(scenario, AutoAlignConfig::default());
    let report = align.solve().unwrap();
    let transform = truth(scenario.tilt);
    let rotation_error = report
        .world_to_vr
        .rotation
        .angle_to(&transform.rotation)
        .to_degrees();
    let translation_error = (report.world_to_vr.translation - transform.translation).norm();
    let offset_errors: Vec<_> = report
        .offsets_m
        .iter()
        .zip(OFFSETS)
        .map(|(a, b)| (a - b).norm())
        .collect();
    println!(
        "synthetic: rotation_deg={rotation_error:.6}, translation_m={translation_error:.6}, offset_errors_m={offset_errors:?}, lag_s={}, train_rms_m={}, validation_rms_m={}, validation_max_m={}, raw_validation_rms_m={}, conditioning={}, time_info={}, alternative={}, gates={:?}",
        report.time_offset_s,
        report.training.rms_m,
        report.validation.rms_m,
        report.validation.max_error_m,
        report.validation.all_rms_m,
        report.conditioning_ratio,
        report.time_information_m_s,
        report.time_alternative_loss_ratio,
        report.failed_gates
    );
    assert!(report.passed, "{:?}", report.failed_gates);
    assert!(rotation_error < 1.0);
    assert!(translation_error < 0.025);
    assert!(offset_errors.iter().all(|e| *e < 0.02));
    assert!((report.time_offset_s - 0.04).abs() < 0.008);
    assert!(report.validation.all_max_error_m > report.validation.max_error_m);
    assert_eq!(
        report,
        align.solve().unwrap(),
        "fixed input must be deterministic"
    );
}

#[test]
fn refuses_static_planar_and_unexcited_rotations() {
    for (motion, expected) in [
        (Motion::Still, AutoAlignError::InsufficientTranslation),
        (Motion::Planar, AutoAlignError::PlanarOrCollinear),
        (Motion::NoWristRotation, AutoAlignError::LeftWristRotation),
        (Motion::OneAxisRotation, AutoAlignError::HeadRotation),
    ] {
        let align = feed(
            Scenario {
                motion,
                ..Scenario::default()
            },
            AutoAlignConfig::default(),
        );
        assert_eq!(align.solve().unwrap_err(), expected);
    }
}

#[test]
fn validation_is_held_out_and_cannot_repair_a_bad_later_block() {
    let align = feed(
        Scenario {
            validation_shift: 0.09,
            ..Scenario::default()
        },
        AutoAlignConfig::default(),
    );
    let report = align.solve().unwrap();
    assert!(!report.passed);
    assert!(
        report
            .failed_gates
            .contains(&AutoAlignGate::ValidationResidual)
    );
    assert!(report.training.rms_m < 0.002);
    assert!(report.validation.rms_m > 0.07);
    assert!((report.world_to_vr.translation - truth(0.02).translation).norm() < 0.002);
}

#[test]
fn rejects_excessive_offsets_tilt_and_lag_boundary() {
    let report = feed(
        Scenario {
            large_offset: true,
            tilt: 0.15,
            latency: 0.2,
            ..Scenario::default()
        },
        AutoAlignConfig::default(),
    )
    .solve()
    .unwrap();
    assert!(!report.passed);
    for gate in [
        AutoAlignGate::OffsetMagnitude,
        AutoAlignGate::GravityTilt,
        AutoAlignGate::TimeAtBoundary,
    ] {
        assert!(
            report.failed_gates.contains(&gate),
            "{:?}",
            report.failed_gates
        );
    }
}

#[test]
fn time_offset_confounded_with_world_yaw_and_translation_fails() {
    // Constant screw motion has 3D position spread, but time can be exchanged
    // exactly for a yaw and vertical translation. Independent Q(t) still excites
    // every device's (zero-valued) offset, so rotation coverage is not the issue.
    let report = feed(
        Scenario {
            motion: Motion::Screw,
            ..Scenario::default()
        },
        AutoAlignConfig::default(),
    )
    .solve()
    .unwrap();
    assert!(!report.passed);
    assert!(
        report
            .failed_gates
            .contains(&AutoAlignGate::TimeUnobservable)
    );
    assert!(report.failed_gates.contains(&AutoAlignGate::Conditioning));
    assert!(report.failed_gates.contains(&AutoAlignGate::TimeAmbiguous));
}

#[test]
fn scale_error_is_reported_without_scaling_the_transform() {
    let report = feed(
        Scenario {
            camera_scale: 1.15,
            ..Scenario::default()
        },
        AutoAlignConfig::default(),
    )
    .solve()
    .unwrap();
    assert!(!report.passed);
    assert!(report.failed_gates.contains(&AutoAlignGate::ScaleMismatch));
    assert!((report.world_to_vr.rotation.norm() - 1.0).abs() < 1e-12);
}

#[test]
fn completely_bad_validation_cannot_pass_by_discarding_every_point() {
    let report = feed(
        Scenario {
            validation_shift: 0.8,
            ..Scenario::default()
        },
        AutoAlignConfig::default(),
    )
    .solve()
    .unwrap();
    assert!(!report.passed);
    assert!(
        report
            .failed_gates
            .contains(&AutoAlignGate::TooManyOutliers)
    );
    assert!(report.validation.all_rms_m > 0.7);
}

#[test]
fn camera_anatomy_confidence_and_interpolation_gaps_are_checked() {
    let joints = [
        (Joint::LeftEar, Point3::new(-0.08, 1.6, 0.0), 0.95),
        (Joint::RightEar, Point3::new(0.08, 1.6, 0.0), 0.95),
        (Joint::LeftShoulder, Point3::new(-0.2, 1.3, 0.0), 0.95),
        (Joint::RightShoulder, Point3::new(0.2, 1.3, 0.0), 0.95),
        (Joint::LeftElbow, Point3::new(-0.4, 1.2, 0.1), 0.95),
        (Joint::RightElbow, Point3::new(0.4, 1.2, 0.1), 0.95),
        (Joint::LeftWrist, Point3::new(-0.5, 1.0, 0.0), 0.95),
        (Joint::RightWrist, Point3::new(0.5, 1.0, 0.0), 0.95),
    ];
    let mut align = AutoAlignment::new(AutoAlignConfig::default()).unwrap();
    for t in [1.0, 1.02, 2.0] {
        for device in [VrDevice::Head, VrDevice::LeftWrist, VrDevice::RightWrist] {
            align
                .push_vr(&VrPoseSample {
                    device,
                    pose: Pose3::identity(),
                    received_at: HostTime::from_secs_f64(t),
                })
                .unwrap();
        }
    }
    let mut bad = joints;
    bad[0].2 = 0.1; // No ears-to-shoulders fallback.
    bad[6].1.x = -5.0;
    align
        .push_camera(HostTime::from_secs_f64(1.01), &bad)
        .unwrap();
    assert_eq!(align.progress().samples_used, [0, 0, 1]);
    align
        .push_camera(HostTime::from_secs_f64(1.5), &joints)
        .unwrap();
    align
        .push_camera(HostTime::from_secs_f64(2.1), &joints)
        .unwrap();
    assert_eq!(align.progress().samples_used, [0, 0, 1]); // No gap interpolation or extrapolation.
}

#[test]
fn invalid_and_missing_inputs_fail_closed() {
    assert!(matches!(
        AutoAlignment::new(AutoAlignConfig {
            max_tilt_deg: f64::NAN,
            ..AutoAlignConfig::default()
        }),
        Err(AutoAlignError::InvalidConfig)
    ));
    let mut align = AutoAlignment::new(AutoAlignConfig::default()).unwrap();
    assert_eq!(
        align.solve().unwrap_err(),
        AutoAlignError::InsufficientSamples
    );
    let json = serde_json::to_value(align.progress()).unwrap();
    assert!(json.get("world_to_vr").is_none());
    assert_eq!(
        align.push_camera(
            HostTime(1),
            &[(Joint::Nose, Point3::new(f64::NAN, 0.0, 0.0), 1.0)]
        ),
        Err(AutoAlignError::InvalidSample)
    );
    let joint = (Joint::Nose, Point3::origin(), 0.9);
    assert_eq!(
        align.push_camera(HostTime(1), &[joint, joint]),
        Err(AutoAlignError::InvalidSample)
    );
    align.push_camera(HostTime(1), &[]).unwrap();
    assert_eq!(
        align.push_camera(HostTime(1), &[]),
        Err(AutoAlignError::NonMonotonicTime)
    );
    let mut vr = VrPoseSample {
        device: VrDevice::Head,
        pose: Pose3::identity(),
        received_at: HostTime(1),
    };
    vr.pose.position.x = f64::INFINITY;
    assert_eq!(align.push_vr(&vr), Err(AutoAlignError::InvalidSample));
    vr.pose.position.x = 0.0;
    align.push_vr(&vr).unwrap();
    assert_eq!(align.push_vr(&vr), Err(AutoAlignError::NonMonotonicTime));
}
