//! Synthetic experiments only; no physical cameras, height, floor or gravity
//! were measured. The ignored sweep prints actual results, including failures.

mod body_anchored_support;

use body_anchored_support::{
    Fixture, HEIGHT, body, camera, key, print_metrics, similarity, triangulate,
};
use mocap_calibration::body_anchored::{
    BodyAnchoredCalibration, BodyAnchoredConfig, BodyAnchoredError, BodyAnchoredGate,
    CalibrationConfidence,
};
use mocap_core::{HostTime, Joint, Point3, Quat, Vec3};
use nalgebra::Vector2;

/// Independent image-only outlier check; truth is used only after reconstruction.
/// Reject temporal reversals, ill-conditioned rays and image errors, never 3D truth errors.
fn checked_noisy_rms(
    fixture: &Fixture,
    report: &mocap_calibration::body_anchored::BodyAnchoredReport,
) -> f64 {
    // Independent, deliberately conservative evaluator: omit an isolated
    // reversed frame instead of relying on the solver's relabelled observations.
    let reversals: Vec<Vec<bool>> = fixture
        .streams
        .iter()
        .map(|stream| {
            let pixel = |f: &body_anchored_support::Frame, j: Joint| {
                f.points
                    .iter()
                    .find(|p| p.0 == j)
                    .map(|p| Vector2::new(p.1, p.2))
            };
            (0..stream.len())
                .map(|i| {
                    if i == 0 || i + 1 == stream.len() {
                        return false;
                    }
                    [i - 1, i + 1].iter().all(|&neighbor| {
                        let costs: Vec<_> = Joint::ALL
                            .iter()
                            .filter(|j| j.index() < j.mirrored().index())
                            .filter_map(|&j| {
                                let l = pixel(&stream[i], j)?;
                                let r = pixel(&stream[i], j.mirrored())?;
                                let a = pixel(&stream[neighbor], j)?;
                                let b = pixel(&stream[neighbor], j.mirrored())?;
                                Some((
                                    (l - a).norm_squared() + (r - b).norm_squared(),
                                    (l - b).norm_squared() + (r - a).norm_squared(),
                                ))
                            })
                            .collect();
                        costs.len() >= 4
                            && costs.iter().map(|v| v.1).sum::<f64>()
                                < 0.25 * costs.iter().map(|v| v.0).sum::<f64>()
                    })
                })
                .collect()
        })
        .collect();
    let mut reconstructed = Vec::new();
    let mut truth = Vec::new();
    let mut rejected = 0;
    let mut eligible = 0;
    let mut omitted_views = 0;
    let mut observed_views = 0;
    for n in 0..120 {
        let start = 1.0 + fixture.duration * 0.7 + 0.25;
        let end = 1.0 + fixture.duration - 0.25;
        let time = start + n as f64 / 119.0 * (end - start);
        for j in Joint::ALL {
            let views: Vec<_> = report
                .cameras
                .iter()
                .filter_map(|c| {
                    let stream = &fixture.streams[c.camera.index as usize];
                    let time = time + c.lag_s;
                    let i = stream.partition_point(|f| f.time < time);
                    let pixel = |f: &body_anchored_support::Frame| {
                        f.points
                            .iter()
                            .find(|p| p.0 == j)
                            .map(|p| Vector2::new(p.1, p.2))
                    };
                    let (p, usable) =
                        if let Some(f) = stream.get(i).filter(|f| (f.time - time).abs() < 1e-8) {
                            (pixel(f)?, !reversals[c.camera.index as usize][i])
                        } else {
                            if i == 0 || i == stream.len() {
                                return None;
                            }
                            let (a, b) = (&stream[i - 1], &stream[i]);
                            (
                                pixel(a)?.lerp(&pixel(b)?, (time - a.time) / (b.time - a.time)),
                                !reversals[c.camera.index as usize][i - 1]
                                    && !reversals[c.camera.index as usize][i],
                            )
                        };
                    Some((c.model, p, usable))
                })
                .collect();
            if views.len() < 2 {
                continue;
            }
            eligible += 1;
            observed_views += views.len();
            omitted_views += views.iter().filter(|v| !v.2).count();
            let (models, pixels): (Vec<_>, Vec<_>) = views
                .into_iter()
                .filter(|v| v.2)
                .map(|(m, p, _)| (m, p))
                .unzip();
            if models.len() < 2 {
                rejected += 1;
                continue;
            }
            let normal =
                models
                    .iter()
                    .zip(&pixels)
                    .fold(mocap_core::Mat3::zeros(), |sum, (m, p)| {
                        let ray = m.pixel_ray_world(p.x, p.y);
                        sum + mocap_core::Mat3::identity() - ray * ray.transpose()
                    });
            let eigen = normal.symmetric_eigen().eigenvalues;
            if eigen.min() / eigen.max() < 0.002 {
                rejected += 1;
                continue;
            }
            let point = triangulate(&models, &pixels).filter(|p| {
                models.iter().zip(&pixels).all(|(m, o)| {
                    m.project(p).is_some_and(|q| {
                        (q - o).norm() * 720.0 / m.intrinsics.size.height as f64 <= 18.0
                    })
                })
            });
            if let Some(p) = point {
                reconstructed.push(p);
                truth.push(body(time)[j.index()]);
            } else {
                rejected += 1;
            }
        }
    }
    let rms = similarity(&reconstructed, &truth).rms;
    println!(
        "  checked_noisy: samples={} rejected={rejected} eligible={eligible} omitted_views={omitted_views}/{observed_views} rms_mm={:.3}",
        reconstructed.len(),
        rms * 1000.0
    );
    assert!(
        rejected * 10 <= eligible,
        "image outlier fraction exceeds 10%"
    );
    assert!(
        omitted_views * 10 <= observed_views,
        "temporal outlier fraction exceeds 10%"
    );
    rms
}

/// Almost three seconds upright, then 27 seconds walking and swinging arms.
/// Independent streams contain noise, missing points and isolated label swaps.
fn guided_fixture(cameras: usize, sigma: f64, seed: u64) -> Fixture {
    let mut fixture = Fixture::new(cameras, 0.0, 0.0, false, true);
    fixture.duration = 29.0;
    let mut state = seed;
    let mut uniform = || {
        state = state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((state >> 11) as f64 + 0.5) / (1_u64 << 53) as f64
    };
    for (c, stream) in fixture.streams.iter_mut().enumerate() {
        stream.clear();
        for n in 0..900 {
            let time = 0.1 + n as f64 / 30.0;
            let pose = body(if time < 3.0 { 3.0 - 1e-6 } else { time });
            let swap = (n + c * 23) % 127 == 29;
            let points = Joint::ALL
                .iter()
                .filter_map(|joint| {
                    if uniform() < 0.08 {
                        return None;
                    }
                    let p = fixture.models[c].project(&pose[joint.index()])?;
                    let r = (-2.0 * uniform().ln()).sqrt() * sigma;
                    let angle = std::f64::consts::TAU * uniform();
                    Some((
                        if swap { joint.mirrored() } else { *joint },
                        p.x + r * angle.cos(),
                        p.y + r * angle.sin(),
                        0.95,
                    ))
                })
                .collect();
            stream.push(body_anchored_support::Frame {
                time: time + body_anchored_support::LAGS[c],
                points,
            });
        }
    }
    fixture
}

#[test]
#[ignore = "guided 30 Hz sequence and deterministic seed sweep"]
fn guided_camera_count_targets() {
    for seed in [0x6b65_676c_6f77_2026, 73, 2027] {
        for cameras in [2, 3, 4] {
            let fixture = guided_fixture(cameras, 2.0, seed);
            let calibration = fixture.calibration(false, Some(HEIGHT));
            let start = std::time::Instant::now();
            let report = calibration.solve().unwrap();
            let seconds = start.elapsed().as_secs_f64();
            let measured = print_metrics(
                &fixture,
                &report,
                &format!("guided seed={seed} cameras={cameras} seconds={seconds:.3}"),
            );
            assert!(
                report.passed,
                "seed={seed} cameras={cameras}: {:?}",
                report.failed_gates
            );
            let checked = checked_noisy_rms(&fixture, &report);
            let measured = measured.unwrap();
            assert!(checked <= if cameras == 2 { 0.05 } else { 0.04 });
            assert!(measured.floor_rms_m <= 0.03);
            assert!(measured.up_error_deg <= 3.0);
            assert!(measured.scale_error_fraction <= 0.05);
            assert!(seconds < 10.0);
        }
    }
}

#[test]
#[ignore = "full solves for narrow baseline and planar-motion degeneracy"]
fn narrow_views_and_planar_motion_are_rejected() {
    for planar in [false, true] {
        let mut fixture = Fixture::new(2, 24.0, 0.0, false, false);
        if !planar {
            fixture.models[1] = fixture.models[0];
            fixture.models[1].extrinsics.rotation *=
                Quat::from_axis_angle(&Vec3::y_axis(), -10_f64.to_radians());
        }
        for (c, stream) in fixture.streams.iter_mut().enumerate() {
            for frame in stream {
                let pose = body(frame.time);
                frame.points = Joint::ALL
                    .iter()
                    .map(|j| {
                        let mut p = pose[j.index()];
                        if planar {
                            p.z = 0.0;
                        }
                        let pixel = fixture.models[c].project(&p).unwrap();
                        (*j, pixel.x, pixel.y, 0.95)
                    })
                    .collect();
            }
        }
        let report = fixture.calibration(false, Some(HEIGHT)).solve().unwrap();
        println!("degenerate planar={planar} gates={:?}", report.failed_gates);
        assert!(!report.passed);
        assert!(
            report
                .failed_gates
                .contains(&BodyAnchoredGate::DegenerateGeometry)
        );
    }
}

fn empty(height: Option<f64>, cameras: usize) -> BodyAnchoredCalibration {
    let mut calibration =
        BodyAnchoredCalibration::new(BodyAnchoredConfig::default(), height).unwrap();
    for c in 0..cameras {
        let intrinsics = camera(c).intrinsics;
        calibration
            .add_camera(
                key(c),
                intrinsics.size.width,
                intrinsics.size.height,
                Some(intrinsics),
            )
            .unwrap();
    }
    calibration
}

#[test]
fn fixture_has_constant_symmetric_bones_and_ground_contacts() {
    let lengths = [
        (Joint::LeftHip, Joint::LeftKnee, 0.255),
        (Joint::RightHip, Joint::RightKnee, 0.255),
        (Joint::LeftKnee, Joint::LeftAnkle, 0.255),
        (Joint::RightKnee, Joint::RightAnkle, 0.255),
        (Joint::LeftShoulder, Joint::LeftElbow, 0.186),
        (Joint::RightShoulder, Joint::RightElbow, 0.186),
        (Joint::LeftElbow, Joint::LeftWrist, 0.146),
        (Joint::RightElbow, Joint::RightWrist, 0.146),
    ];
    let mut contacts = [0; 2];
    let mut contact_transitions = [0; 2];
    let mut previous: [Option<Point3>; 2] = [None, None];
    for n in 0..1000 {
        let pose = body(n as f64 / 40.0);
        for (a, b, ratio) in lengths {
            assert!(((pose[a.index()] - pose[b.index()]).norm() - HEIGHT * ratio).abs() < 1e-12);
        }
        let ear_height = (pose[Joint::LeftEar.index()].y + pose[Joint::RightEar.index()].y) * 0.5;
        if n < 120 {
            assert!((ear_height / HEIGHT - 0.936).abs() < 1e-12);
            for (hip, knee, ankle) in [
                (Joint::LeftHip, Joint::LeftKnee, Joint::LeftAnkle),
                (Joint::RightHip, Joint::RightKnee, Joint::RightAnkle),
            ] {
                let upper = (pose[knee.index()] - pose[hip.index()]).normalize();
                let lower = (pose[ankle.index()] - pose[knee.index()]).normalize();
                assert!(upper.dot(&lower) > 0.94, "standing knees must be straight");
            }
        } else {
            assert!((ear_height / HEIGHT - 0.913).abs() <= 0.002 + 1e-12);
        }
        for (side, joint) in [Joint::LeftHeel, Joint::RightHeel].iter().enumerate() {
            let p = pose[joint.index()];
            assert!(p.y >= -1e-12);
            if p.y.abs() < 1e-12 {
                contacts[side] += 1;
                if let Some(last) = previous[side]
                    && (p - last).norm() > 1e-9
                {
                    contact_transitions[side] += 1;
                }
                previous[side] = Some(p);
            } else {
                previous[side] = None;
            }
        }
    }
    assert!(contacts.iter().all(|n| *n > 500));
    assert_eq!(contact_transitions, [0, 0], "stance foot must stay fixed");
}

#[test]
fn independent_metric_helpers_preserve_geometry_and_reject_reflection() {
    let models: Vec<_> = (0..4).map(camera).collect();
    let truth: Vec<_> = (0..12).flat_map(|n| body(n as f64 * 0.7)).collect();
    let recovered: Vec<_> = truth
        .iter()
        .map(|p| {
            let pixels: Vec<_> = models.iter().map(|m| m.project(p).unwrap()).collect();
            triangulate(&models, &pixels).unwrap()
        })
        .collect();
    assert!(similarity(&recovered, &truth).rms < 1e-10);
    let rotation = Quat::from_euler_angles(0.2, -0.4, 0.3);
    let transformed: Vec<_> = truth
        .iter()
        .map(|p| Point3::from(rotation * p.coords * 1.7 + Vec3::new(3.0, -2.0, 0.7)))
        .collect();
    let aligned = similarity(&transformed, &truth);
    assert!(aligned.rms < 1e-12);
    assert!((aligned.scale - 1.0 / 1.7).abs() < 1e-12);
    let mirrored: Vec<_> = truth.iter().map(|p| Point3::new(-p.x, p.y, p.z)).collect();
    assert!(similarity(&mirrored, &truth).rms > 0.10);
}

#[test]
fn no_cameras_and_missing_height_are_explicit_gates() {
    let report = empty(None, 0).solve().unwrap();
    assert!(!report.passed);
    assert!(
        report
            .failed_gates
            .contains(&BodyAnchoredGate::TooFewCameras)
    );
    assert!(
        report
            .failed_gates
            .contains(&BodyAnchoredGate::HeightMissing)
    );
    assert!(report.world.is_none());
}

#[test]
fn invalid_heights_cannot_create_metric_world() {
    for height in [f64::NAN, f64::INFINITY, -1.0, 0.0, 0.3, 3.5] {
        let report = empty(Some(height), 2).solve().unwrap();
        assert!(!report.passed);
        assert!(
            report
                .failed_gates
                .contains(&BodyAnchoredGate::HeightOutOfRange),
            "height={height}"
        );
        assert!(report.world.is_none());
    }
}

#[test]
fn invalid_samples_are_rejected_without_consuming_timestamp() {
    let mut calibration = empty(Some(HEIGHT), 2);
    let t = HostTime::from_secs_f64(1.0);
    assert_eq!(
        calibration.push_keypoints(key(0), HostTime::from_nanos(-1), &[]),
        Err(BodyAnchoredError::InvalidSample)
    );
    for points in [
        vec![(Joint::Nose, f64::NAN, 100.0, 0.9)],
        vec![(Joint::Nose, 100.0, f64::INFINITY, 0.9)],
        vec![(Joint::Nose, 100.0, 100.0, f32::NAN)],
        vec![(Joint::Nose, 100.0, 100.0, 1.1)],
        vec![(Joint::Nose, -1.0, 100.0, 0.9)],
        vec![(Joint::Nose, 1280.0, 100.0, 0.9)],
        vec![(Joint::Nose, 100.0, 960.0, 0.9)],
        vec![
            (Joint::Nose, 100.0, 100.0, 0.9),
            (Joint::Nose, 101.0, 100.0, 0.9),
        ],
    ] {
        assert_eq!(
            calibration.push_keypoints(key(0), t, &points),
            Err(BodyAnchoredError::InvalidSample)
        );
    }
    calibration
        .push_keypoints(key(0), t, &[(Joint::Nose, 100.0, 100.0, 0.9)])
        .unwrap();
    assert_eq!(
        calibration.push_keypoints(key(0), t, &[]),
        Err(BodyAnchoredError::NonMonotonicTime)
    );
    assert_eq!(
        calibration.push_keypoints(key(9), t, &[]),
        Err(BodyAnchoredError::Camera)
    );
    assert_eq!(calibration.progress()[0].frames, 1);
}

#[test]
fn collector_bounds_frames_and_ignores_low_confidence_joints() {
    let mut calibration = empty(Some(HEIGHT), 2);
    let low_confidence: Vec<_> = Joint::ALL
        .iter()
        .map(|j| (*j, 640.0, 480.0, 0.49))
        .collect();
    for n in 0..3000 {
        calibration
            .push_keypoints(
                key(0),
                HostTime::from_secs_f64(n as f64 * 0.04),
                if n == 0 { &low_confidence } else { &[] },
            )
            .unwrap();
    }
    let progress = calibration.progress();
    assert_eq!(progress[0].frames, 3000);
    assert_eq!(progress[0].usable_frames, 0);
    assert_eq!(
        calibration.push_keypoints(key(0), HostTime::from_secs_f64(120.0), &[]),
        Err(BodyAnchoredError::Capacity)
    );
    assert_eq!(
        calibration.push_keypoints(key(0), HostTime::from_secs_f64(119.96), &[]),
        Err(BodyAnchoredError::NonMonotonicTime)
    );
}

#[test]
fn sparse_samples_do_not_pass_collection_gate() {
    let fixture = Fixture::new(2, 0.5, 0.0, false, false);
    let calibration = fixture.calibration(true, Some(HEIGHT));
    let report = calibration.solve().unwrap();
    assert!(!report.passed);
    assert!(
        report
            .failed_gates
            .contains(&BodyAnchoredGate::TooFewSharedFrames)
    );
}

#[test]
fn stationary_subject_is_rejected_before_numerical_fit() {
    let mut fixture = Fixture::new(2, 3.0, 0.0, false, false);
    for stream in &mut fixture.streams {
        let first = stream[0].points.clone();
        for frame in stream {
            frame.points.clone_from(&first);
        }
    }
    let calibration = fixture.calibration(true, Some(HEIGHT));
    let progress = calibration.progress();
    assert!(progress.iter().all(|p| p.motion_fraction < 1e-10));
    let report = calibration.solve().unwrap();
    assert!(!report.passed);
    assert!(
        report
            .failed_gates
            .contains(&BodyAnchoredGate::InsufficientMotion)
    );
}

#[test]
fn tiny_image_coverage_cannot_pass_collection_gate() {
    let mut fixture = Fixture::new(2, 24.0, 0.0, false, false);
    for stream in &mut fixture.streams {
        for frame in stream {
            for (_, u, v, _) in &mut frame.points {
                *u = 640.0 + (*u - 640.0) * 0.04;
                *v = 480.0 + (*v - 480.0) * 0.04;
            }
        }
    }
    let report = fixture.calibration(true, Some(HEIGHT)).solve().unwrap();
    assert!(!report.passed);
    assert!(
        report
            .failed_gates
            .contains(&BodyAnchoredGate::InsufficientCoverage)
    );
}

#[test]
fn disjoint_camera_times_cannot_supply_shared_frames() {
    let mut fixture = Fixture::new(2, 3.0, 0.0, false, false);
    for frame in &mut fixture.streams[1] {
        frame.time += 10.0;
    }
    let report = fixture.calibration(true, Some(HEIGHT)).solve().unwrap();
    assert!(!report.passed);
    assert!(
        report
            .failed_gates
            .contains(&BodyAnchoredGate::TooFewSharedFrames)
    );
}

#[test]
fn coincident_views_do_not_establish_camera_baseline() {
    let mut fixture = Fixture::new(2, 24.0, 0.0, false, false);
    fixture.models[1] = fixture.models[0];
    let first: Vec<_> = fixture.streams[0]
        .iter()
        .map(|f| f.points.clone())
        .collect();
    for (frame, points) in fixture.streams[1].iter_mut().zip(first) {
        frame.points = points;
    }
    let report = fixture.calibration(true, Some(HEIGHT)).solve().unwrap();
    assert!(!report.passed);
    assert!(
        report
            .failed_gates
            .contains(&BodyAnchoredGate::DegenerateGeometry),
        "{:?}",
        report.failed_gates
    );
}

#[test]
#[ignore = "synthetic holdout-only corruption requires a full calibration solve"]
fn holdout_only_corruption_cannot_be_hidden_by_clean_training() {
    let mut fixture = Fixture::new(2, 24.0, 0.0, false, false);
    let clean = fixture.calibration(true, Some(HEIGHT)).solve().unwrap();
    assert!(clean.passed, "{:?}", clean.failed_gates);
    // After the training split plus guard, add alternating camera-specific
    // vertical errors. Neither camera's clean training trajectory is changed.
    for (c, stream) in fixture.streams.iter_mut().enumerate() {
        for (n, frame) in stream.iter_mut().enumerate() {
            if frame.time > 18.2 {
                for (joint, _, v, _) in &mut frame.points {
                    *v += if (joint.index() + n + c) % 2 == 0 {
                        65.0
                    } else {
                        -65.0
                    };
                }
            }
        }
    }
    let report = fixture.calibration(true, Some(HEIGHT)).solve().unwrap();
    assert_eq!(report.world, clean.world);
    for (corrupted, original) in report.cameras.iter().zip(&clean.cameras) {
        assert_eq!(corrupted.model, original.model);
        assert_eq!(corrupted.lag_s, original.lag_s);
        assert_eq!(corrupted.training, original.training);
    }
    assert_eq!(report.cameras.len(), clean.cameras.len());
    let _ = print_metrics(&fixture, &report, "holdout_only_corruption");
    assert!(!report.passed);
    assert!(
        report
            .failed_gates
            .contains(&BodyAnchoredGate::ResidualTooHigh),
        "{:?}",
        report.failed_gates
    );
}

#[test]
fn clean_two_known_cameras_retain_supplied_intrinsics() {
    let fixture = Fixture::new(2, 24.0, 0.0, false, false);
    let calibration = fixture.calibration(true, Some(HEIGHT));
    println!("collection={:?}", calibration.progress());
    let report = calibration.solve().unwrap();
    let metrics = print_metrics(&fixture, &report, "clean_two_known");
    assert_eq!(report.cameras.len(), 2, "{:?}", report.failed_gates);
    assert_eq!(
        report.confidence,
        CalibrationConfidence::TwoCameraConsistencyOnly
    );
    for camera in &report.cameras {
        assert_eq!(
            camera.model.intrinsics,
            fixture.models[camera.camera.index as usize].intrinsics
        );
        assert!(camera.training.samples > 0 && camera.holdout.samples > 0);
        assert!(camera.holdout.rms_px.is_finite());
    }
    assert!(report.passed, "{:?}", report.failed_gates);
    let metrics = metrics.unwrap();
    assert!(metrics.similarity_rms_m < 0.01);
    assert!(metrics.scale_error_fraction < 0.05);
    assert!(metrics.max_camera_center_error_m < 0.005);
    assert!(metrics.max_optical_angle_error_deg < 0.2);
    assert!(metrics.max_baseline_error_fraction < 0.01);
    assert!(metrics.floor_rms_m < 0.01);
    assert!(metrics.up_error_deg < 0.5);
    assert!(metrics.facing_error_deg < 0.5);
}

#[test]
#[ignore = "focused realistic unknown-focal synthetic target measurement"]
fn metrics_suggested_targets() {
    let fixture = Fixture::new(3, 24.0, 2.0, true, true);
    let started = std::time::Instant::now();
    let report = fixture.calibration(false, Some(HEIGHT)).solve().unwrap();
    let measured = print_metrics(
        &fixture,
        &report,
        &format!(
            "focused_3cams_unknown_focal_sigma2_missing8pct_sparse_lr_swaps_lags elapsed_s={:.3}",
            started.elapsed().as_secs_f64()
        ),
    );
    if let Some(m) = measured {
        println!(
            "suggested_targets: rms_3d_le40mm={} up_le3deg={} floor_le30mm={} scale_le5pct={} focal_le15pct={} baseline_le10pct={} achieved={}",
            m.noisy_holdout_similarity_rms_m.is_some_and(|r| r <= 0.040),
            m.up_error_deg <= 3.0,
            m.floor_rms_m <= 0.030,
            m.scale_error_fraction <= 0.05,
            m.max_focal_error_fraction <= 0.15,
            m.max_baseline_error_fraction <= 0.10,
            report.passed
                && m.noisy_holdout_similarity_rms_m.is_some_and(|r| r <= 0.040)
                && m.up_error_deg <= 3.0
                && m.floor_rms_m <= 0.030
                && m.scale_error_fraction <= 0.05
        );
    } else {
        println!(
            "suggested_targets: achieved=false geometry_unavailable=true gates={:?}",
            report.failed_gates
        );
    }
    assert_eq!(report.passed, report.failed_gates.is_empty());
}

#[test]
#[ignore = "two synthetic solves showing height-input metric-scale sensitivity"]
fn entered_height_bias_propagates_to_metric_scale() {
    let fixture = Fixture::new(2, 24.0, 0.0, false, false);
    let truth_baseline =
        (fixture.models[0].extrinsics.center() - fixture.models[1].extrinsics.center()).norm();
    for height_factor in [0.95, 1.05] {
        let report = fixture
            .calibration(true, Some(HEIGHT * height_factor))
            .solve()
            .unwrap();
        assert!(report.passed, "{:?}", report.failed_gates);
        let baseline = (report.cameras[0].model.extrinsics.center()
            - report.cameras[1].model.extrinsics.center())
        .norm();
        println!(
            "height_input_error_pct={:.3} metric_baseline_error_pct={:.3}",
            (height_factor - 1.0) * 100.0,
            (baseline / truth_baseline - 1.0) * 100.0
        );
        assert!((baseline / truth_baseline - height_factor).abs() < 1e-6);
    }
}

/// Execute explicitly with --ignored --nocapture. Acceptance is not assumed:
/// failures remain visible and do not lead to weakened production thresholds.
#[test]
#[ignore = "18 realistic synthetic calibration solves; print measurements, not hardware claims"]
fn noisy_camera_count_focal_and_timing_sweep() {
    for cameras in [2, 3, 4] {
        for known in [true, false] {
            for sigma in [1.0, 2.0, 4.0] {
                let fixture = Fixture::new(cameras, 24.0, sigma, true, true);
                let started = std::time::Instant::now();
                let report = fixture.calibration(known, Some(HEIGHT)).solve().unwrap();
                let measured = print_metrics(
                    &fixture,
                    &report,
                    &format!(
                        "cameras={cameras} known={known} sigma_px={sigma} missing=8pct sparse_lr_swaps=true lagged=true elapsed_s={:.3}",
                        started.elapsed().as_secs_f64()
                    ),
                );
                assert_eq!(report.passed, report.failed_gates.is_empty());
                if cameras == 4 && known && sigma <= 2.0 {
                    assert!(
                        report.passed,
                        "4 known cameras sigma={sigma}: {:?}",
                        report.failed_gates
                    );
                }
                if cameras == 4 && !known && sigma == 2.0 {
                    assert!(
                        report.passed,
                        "4 unknown cameras sigma=2: {:?}",
                        report.failed_gates
                    );
                    let m = measured.expect("accepted calibration must have geometry measurements");
                    assert!(m.noisy_holdout_similarity_rms_m.is_some_and(|r| r <= 0.040));
                    assert!(m.scale_error_fraction <= 0.05);
                    assert!(m.floor_rms_m <= 0.030);
                    assert!(m.up_error_deg <= 3.0);
                    assert!(m.max_focal_error_fraction <= 0.15);
                    assert!(m.max_baseline_error_fraction <= 0.10);
                }
                if cameras == 2 {
                    assert_eq!(
                        report.confidence,
                        CalibrationConfidence::TwoCameraConsistencyOnly
                    );
                }
                for camera in &report.cameras {
                    assert!(
                        camera.model.intrinsics.fx.is_finite() && camera.model.intrinsics.fx > 0.0
                    );
                    assert!(camera.holdout.rms_px.is_finite());
                    if known {
                        assert_eq!(
                            camera.model.intrinsics,
                            fixture.models[camera.camera.index as usize].intrinsics
                        );
                    }
                }
            }
        }
    }
}
