use super::*;
use mocap_core::DeviceId;

fn key() -> CameraKey {
    CameraKey {
        device: DeviceId::LOCAL,
        index: 3,
    }
}

fn model() -> CameraModel {
    CameraModel {
        intrinsics: Intrinsics {
            size: ImageSize {
                width: 1280,
                height: 720,
            },
            fx: 930.0,
            fy: 930.0,
            cx: 639.5,
            cy: 359.5,
            distortion: Distortion::default(),
            revision: 1,
        },
        extrinsics: Extrinsics {
            rotation: Quat::from_euler_angles(0.05, -0.16, 0.02),
            translation: Vec3::new(0.08, -0.85, 3.9),
        },
    }
}

fn collection(known: bool, corrupt_holdout: bool, monocular: bool) -> FusedCameraRegistration {
    collection_with_model(model(), known, corrupt_holdout, monocular)
}

fn collection_with_model(
    m: CameraModel,
    known: bool,
    corrupt_holdout: bool,
    monocular: bool,
) -> FusedCameraRegistration {
    let mut s = FusedCameraRegistration::new(
        key(),
        1280,
        720,
        known.then_some(m.intrinsics),
        if monocular { 1 } else { 2 },
    )
    .unwrap();
    for f in 0..100 {
        let time = f as f64 * 0.1;
        let joints: Vec<_> = Joint::ALL
            .iter()
            .enumerate()
            .map(|(j, joint)| {
                let world = Point3::new(
                    (j % 5) as f64 * 0.22 - 0.44 + (time * 1.1).sin() * 0.45,
                    (j / 5) as f64 * 0.36 + 0.06 + (time * 0.8 + j as f64).sin() * 0.08,
                    (time * 0.7 + j as f64 * 0.35).cos() * 0.4,
                );
                let mut p = m.project(&world).unwrap();
                // Deterministic subpixel noise and about 2% gross training outliers.
                p.x += (f as f64 * 1.31 + j as f64 * 0.71).sin() * 0.6;
                p.y += (f as f64 * 0.87 + j as f64 * 1.73).cos() * 0.6;
                if (f * 25 + j) % 53 == 0 {
                    p.x += 65.0;
                    p.y -= 35.0;
                }
                if corrupt_holdout && f >= 70 {
                    p.x += 35.0;
                }
                RegistrationJoint {
                    joint: *joint,
                    world,
                    u: p.x,
                    v: p.y,
                    monocular,
                }
            })
            .collect();
        s.push(HostTime((time * 1e9) as i64), &joints).unwrap();
    }
    s
}

#[test]
fn stored_distortion_and_nonsquare_pixels_are_fixed() {
    let mut m = model();
    m.intrinsics.fy = 970.0;
    m.intrinsics.cx = 650.0;
    m.intrinsics.distortion = Distortion {
        k1: -0.18,
        k2: 0.04,
        p1: 0.001,
        p2: -0.001,
        k3: -0.005,
    };
    let r = collection_with_model(m, true, false, false).solve();
    assert!(r.passed, "{:?}", r.failed_gates);
    let camera = r.camera.unwrap();
    assert_eq!(camera.model.intrinsics, m.intrinsics);
    assert!((camera.model.extrinsics.center() - m.extrinsics.center()).norm() < 0.04);
}

#[test]
fn known_lens_registration_robustly_preserves_metric_world() {
    let s = collection(true, false, false);
    assert_eq!(s.progress().hint, BodyAnchoredHint::Ready);
    let report = s.solve();
    assert!(report.passed, "{:?}", report.failed_gates);
    assert!(!report.monocular_reference);
    let camera = report.camera.unwrap();
    let truth = model();
    let center_error = (camera.model.extrinsics.center() - truth.extrinsics.center()).norm();
    let angle = camera
        .model
        .extrinsics
        .rotation
        .angle_to(&truth.extrinsics.rotation)
        .to_degrees();
    eprintln!(
        "synthetic known registration: center={center_error:.6}m rotation={angle:.6}deg holdout p95={:.4}px",
        camera.holdout.p95_px
    );
    assert!(center_error < 0.04);
    assert!(angle < 0.5);
    assert_eq!(camera.model.intrinsics, truth.intrinsics);
    assert!(camera.holdout.p95_px < 2.0);
}

#[test]
fn unknown_focal_registration_refines_focal_and_pose() {
    let r = collection(false, false, false).solve();
    assert!(r.passed, "{:?}", r.failed_gates);
    let camera = r.camera.unwrap();
    let focal_error = (camera.model.intrinsics.fx / model().intrinsics.fx - 1.0).abs();
    let center_error = (camera.model.extrinsics.center() - model().extrinsics.center()).norm();
    eprintln!(
        "synthetic unknown registration: focal relative={focal_error:.6} center={center_error:.6}m p95={:.4}px std={:?}",
        camera.holdout.p95_px, camera.focal_relative_std
    );
    assert!(focal_error < 0.05);
    assert!(center_error < 0.1);
}

#[test]
fn held_out_motion_cannot_adjust_the_fitted_camera() {
    let clean = collection(true, false, false).solve();
    let corrupted = collection(true, true, false).solve();
    assert!(clean.passed);
    assert!(!corrupted.passed);
    assert!(
        corrupted
            .failed_gates
            .contains(&BodyAnchoredGate::ResidualTooHigh)
    );
    assert_eq!(clean.camera.unwrap().model, corrupted.camera.unwrap().model);
}

#[test]
fn monocular_reference_is_explicit_and_requires_one_installed_camera() {
    let r = collection(true, false, true).solve();
    assert!(r.passed);
    assert!(r.monocular_reference);
    let mut s =
        FusedCameraRegistration::new(key(), 1280, 720, Some(model().intrinsics), 2).unwrap();
    let j = RegistrationJoint {
        joint: Joint::Nose,
        world: Point3::new(0.0, 1.5, 0.0),
        u: 600.0,
        v: 200.0,
        monocular: true,
    };
    assert_eq!(
        s.push(HostTime(0), &[j]),
        Err(BodyAnchoredError::InvalidSample)
    );
}

#[test]
fn bounds_clock_and_empty_collection_fail_closed() {
    let mut s = FusedCameraRegistration::new(key(), 1280, 720, None, 1).unwrap();
    assert!(!s.solve().passed);
    let j = RegistrationJoint {
        joint: Joint::Nose,
        world: Point3::new(0.0, 1.5, 0.0),
        u: 600.0,
        v: 200.0,
        monocular: false,
    };
    assert_eq!(
        s.push(HostTime(0), &[j, j]),
        Err(BodyAnchoredError::InvalidSample)
    );
    let mut nan = j;
    nan.world.x = f64::NAN;
    assert_eq!(
        s.push(HostTime(0), &[nan]),
        Err(BodyAnchoredError::InvalidSample)
    );
    s.push(HostTime(1), &[j]).unwrap();
    assert_eq!(
        s.push(HostTime(1), &[j]),
        Err(BodyAnchoredError::NonMonotonicTime)
    );
    assert!(FusedCameraRegistration::new(key(), 1280, 720, None, 0).is_err());
    assert!(FusedCameraRegistration::new(key(), 1280, 720, None, 4).is_err());
}

#[test]
fn unknown_focal_cannot_be_adopted_from_a_single_frontal_plane() {
    let mut m = model();
    m.extrinsics.rotation = Quat::identity();
    let mut s = FusedCameraRegistration::new(key(), 1280, 720, None, 2).unwrap();
    for f in 0..100 {
        let t = f as f64 * 0.1;
        let joints: Vec<_> = Joint::ALL
            .iter()
            .enumerate()
            .map(|(j, joint)| {
                let world = Point3::new(
                    (j % 5) as f64 * 0.22 - 0.44 + t.sin() * 0.45,
                    (j / 5) as f64 * 0.36 + 0.06,
                    0.0,
                );
                let p = m.project(&world).unwrap();
                RegistrationJoint {
                    joint: *joint,
                    world,
                    u: p.x,
                    v: p.y,
                    monocular: false,
                }
            })
            .collect();
        s.push(HostTime((t * 1e9) as i64), &joints).unwrap();
    }
    let report = s.solve();
    assert!(!report.passed);
    assert!(report.failed_gates.iter().any(|g| matches!(
        g,
        BodyAnchoredGate::OptimizerNotConverged
            | BodyAnchoredGate::UnstableFocal
            | BodyAnchoredGate::DegenerateGeometry
    )));
}
