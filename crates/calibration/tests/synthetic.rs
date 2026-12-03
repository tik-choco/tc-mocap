use mocap_calibration::{
    CalibrationBackend, CalibrationError, RustBackend,
    backend::CalibrationImage,
    board::Board,
    extrinsic::{BoardObservation, CalibrationDataset, ExtrinsicConfig, calibrate_extrinsics},
    monitor::{IndependentSkeleton, MonitorConfig, MonitorStatus, RecalibrationMonitor},
    pnp::{refine_pose, reprojection_residuals, solve_pnp, solve_pnp_with_residuals},
    profile::{CalibrationProfile, CameraConfiguration, Crop, FocusCondition, ProfileMismatch},
    quality::{CriterionKind, QualityConfig, ReprojectionStatistics, evaluate},
    vr_alignment::{
        AlignmentConfig, ContactPoint, ControllerTip, RigidTransform, align_to_vr,
        estimate_rigid_transform,
    },
};
use mocap_core::{
    CameraKey, CameraModel, DeviceId, Distortion, Extrinsics, HostTime, ImageSize, Intrinsics,
    Point3, Pose3, Quat, Vec3,
};
use nalgebra::Vector2;

fn board() -> Board {
    Board {
        squares_x: 7,
        squares_y: 6,
        square_size_m: 0.1,
        marker_size_m: 0.07,
        board_id: "board-1".into(),
    }
}

fn intrinsics(height: u32) -> Intrinsics {
    let scale = height as f64 / 720.0;
    Intrinsics {
        size: ImageSize {
            width: height * 16 / 9,
            height,
        },
        fx: 900.0 * scale,
        fy: 910.0 * scale,
        cx: 640.0 * scale,
        cy: 360.0 * scale,
        distortion: Distortion {
            k1: -0.12,
            k2: 0.025,
            p1: 0.001,
            p2: -0.0008,
            k3: 0.002,
        },
        revision: 1,
    }
}

fn known_pose() -> Extrinsics {
    Extrinsics {
        rotation: Quat::from_euler_angles(0.15, -0.2, 0.06),
        translation: Vec3::new(-0.2, -0.15, 2.4),
    }
}

fn project(points: &[Point3], i: Intrinsics, e: Extrinsics, noise: f64) -> Vec<Vector2<f64>> {
    let c = CameraModel {
        intrinsics: i,
        extrinsics: e,
    };
    points
        .iter()
        .enumerate()
        .map(|(n, p)| {
            c.project(p).unwrap()
                + Vector2::new((n as f64 * 1.73).sin(), (n as f64 * 2.31).cos()) * noise
        })
        .collect()
}

#[test]
fn board_geometry_and_serde_are_metric_and_row_major() {
    let b = board();
    let corners = b.corners().unwrap();
    assert_eq!(corners.len(), 30);
    assert_eq!(corners[0].id, 0);
    assert_eq!(corners[0].position, Point3::new(0.1, 0.1, 0.0));
    assert_eq!(corners[6].position, Point3::new(0.1, 0.2, 0.0));
    assert_eq!(
        serde_json::from_str::<Board>(&serde_json::to_string(&b).unwrap()).unwrap(),
        b
    );
    let mut invalid = b;
    invalid.marker_size_m = invalid.square_size_m;
    assert!(invalid.corners().is_err());
    invalid.square_size_m = f64::NAN;
    assert!(invalid.corners().is_err());
}

#[test]
fn rust_backend_reports_unavailable_images_and_degenerate_empty_intrinsics() {
    let image = CalibrationImage {
        size: ImageSize {
            width: 1,
            height: 1,
        },
        stride: 1,
        pixels: &[0],
    };
    assert!(matches!(
        RustBackend.detect_board(&image, &board()),
        Err(CalibrationError::Unavailable(_))
    ));
    assert!(matches!(
        RustBackend.calibrate_intrinsics(&[]),
        Err(CalibrationError::Degenerate)
    ));
}

#[test]
fn planar_pnp_recovers_pose_with_distortion_and_pixel_noise() {
    let points: Vec<_> = board()
        .corners()
        .unwrap()
        .into_iter()
        .map(|p| p.position)
        .collect();
    let i = intrinsics(720);
    let expected = known_pose();
    let pixels = project(&points, i, expected, 0.15);
    let result = solve_pnp_with_residuals(&points, &pixels, &i).unwrap();
    assert!((result.extrinsics.center() - expected.center()).norm() < 0.008);
    assert!(result.extrinsics.rotation.angle_to(&expected.rotation) < 0.004);
    assert_eq!(result.residuals_px.len(), points.len());
    assert!(result.residuals_px.iter().all(|r| *r < 0.35));
}

#[test]
fn minimal_four_point_pnp_handles_an_arbitrary_world_board_plane() {
    let board_pose = RigidTransform {
        rotation: Quat::from_euler_angles(0.3, 0.6, -0.2),
        translation: Vec3::new(0.7, -0.2, 0.4),
    };
    let points: Vec<_> = [
        Point3::origin(),
        Point3::new(0.6, 0.0, 0.0),
        Point3::new(0.6, 0.4, 0.0),
        Point3::new(0.0, 0.4, 0.0),
    ]
    .iter()
    .map(|p| board_pose.transform_point(p))
    .collect();
    let i = intrinsics(720);
    let expected = known_pose();
    let result = solve_pnp(&points, &project(&points, i, expected, 0.0), &i).unwrap();
    assert!((result.translation - expected.translation).norm() < 1e-7);
    assert!(result.rotation.angle_to(&expected.rotation) < 1e-7);
}

#[test]
fn spatial_dlt_pnp_recovers_pose_with_distortion_and_noise() {
    let points: Vec<_> = (0..24)
        .map(|n| {
            Point3::new(
                (n % 4) as f64 * 0.2 - 0.3,
                ((n / 4) % 3) as f64 * 0.25 - 0.25,
                (n / 12) as f64 * 0.5 - 0.2,
            )
        })
        .collect();
    let i = intrinsics(720);
    let expected = known_pose();
    let pose = solve_pnp(&points, &project(&points, i, expected, 0.15), &i).unwrap();
    assert!((pose.center() - expected.center()).norm() < 0.004);
    assert!(pose.rotation.angle_to(&expected.rotation) < 0.0015);
}

#[test]
fn pnp_rejects_degeneracy_invalid_numbers_and_nonpositive_depth() {
    let i = intrinsics(720);
    let line: Vec<_> = (0..6)
        .map(|n| Point3::new(n as f64 * 0.1, 0.0, 0.0))
        .collect();
    let pixels = project(&line, i, known_pose(), 0.0);
    assert!(matches!(
        solve_pnp(&line, &pixels, &i),
        Err(CalibrationError::Degenerate)
    ));
    assert!(solve_pnp(&line[..3], &pixels[..3], &i).is_err());
    let points: Vec<_> = board()
        .corners()
        .unwrap()
        .into_iter()
        .map(|p| p.position)
        .collect();
    assert!(solve_pnp(&points, &vec![Vector2::new(100.0, 100.0); points.len()], &i).is_err());
    let collinear_pixels: Vec<_> = (0..points.len())
        .map(|n| Vector2::new(n as f64, 100.0))
        .collect();
    assert!(solve_pnp(&points, &collinear_pixels, &i).is_err());
    let mut invalid_pixels = project(&points, i, known_pose(), 0.0);
    invalid_pixels[0].x = f64::NAN;
    assert!(solve_pnp(&points, &invalid_pixels, &i).is_err());
    let behind = Extrinsics {
        rotation: Quat::identity(),
        translation: Vec3::new(0.0, 0.0, -2.0),
    };
    assert!(matches!(
        refine_pose(&points, &project(&points, i, known_pose(), 0.0), &i, behind),
        Err(CalibrationError::NonPositiveDepth)
    ));
    assert!(matches!(
        reprojection_residuals(&points, &project(&points, i, known_pose(), 0.0), &i, behind),
        Err(CalibrationError::NonPositiveDepth)
    ));
    let mut invalid = i;
    invalid.fx = 0.0;
    assert!(solve_pnp(&points, &project(&points, i, known_pose(), 0.0), &invalid).is_err());
}

fn observation(n: u64, i: Intrinsics, pixel_shift: f64, stationary: bool) -> BoardObservation {
    let rotation = if stationary {
        Quat::identity()
    } else {
        Quat::from_euler_angles(
            (n % 3) as f64 * 0.3 - 0.3,
            (n % 4) as f64 * 0.17 - 0.255,
            0.05,
        )
    };
    let center = if stationary {
        Vec3::new(0.0, 0.0, 0.2)
    } else {
        Vec3::new(
            (n % 3) as f64 * 0.9 - 0.9,
            ((n / 3) % 3) as f64 * 0.55 - 0.55,
            (n % 2) as f64 * 0.5,
        )
    };
    let points: Vec<_> = board()
        .corners()
        .unwrap()
        .into_iter()
        .map(|p| Point3::from(rotation * (p.position.coords - Vec3::new(0.35, 0.3, 0.0)) + center))
        .collect();
    let pose = Extrinsics {
        rotation: Quat::identity(),
        translation: Vec3::new(0.0, 0.0, 2.5),
    };
    let scale = i.size.height as f64 / 720.0;
    let mut pixels = project(&points, i, pose, 0.08 * scale);
    for (k, p) in pixels.iter_mut().enumerate() {
        p.x += pixel_shift * scale + (n as f64 * 2.73 + k as f64).sin() * 0.015 * scale;
    }
    BoardObservation::new(
        n,
        HostTime::from_secs_f64(n as f64 * 0.25),
        points,
        pixels,
        rotation * Vec3::z(),
    )
    .unwrap()
}

fn dataset(
    i: Intrinsics,
    validation_shift: f64,
    fit_outlier: bool,
    stationary: bool,
) -> CalibrationDataset {
    let fit = (0..12)
        .map(|n| {
            observation(
                n,
                i,
                if fit_outlier && n == 11 { 40.0 } else { 0.0 },
                stationary,
            )
        })
        .collect();
    let validation = (12..18)
        .map(|n| observation(n, i, validation_shift, stationary))
        .collect();
    CalibrationDataset::new(fit, validation).unwrap()
}

fn criterion(report: &mocap_calibration::quality::QualityReport, kind: CriterionKind) -> bool {
    report
        .criteria
        .iter()
        .find(|c| c.kind == kind)
        .unwrap()
        .passed
}

#[test]
fn multiview_fitting_rejects_outlier_frames_and_passes_independent_quality() {
    let i = intrinsics(720);
    let data = dataset(i, 0.0, true, false);
    let calibration = calibrate_extrinsics(&data, &i, ExtrinsicConfig::default()).unwrap();
    assert_eq!(calibration.rejected_frame_ids(), [11]);
    assert_eq!(calibration.accepted_frame_ids().len(), 11);
    let expected = Vec3::new(0.0, 0.0, 2.5);
    assert!((calibration.extrinsics().translation - expected).norm() < 0.002);
    assert_eq!(calibration.stability().subset_count, 3);
    let quality = evaluate(&calibration, &data, QualityConfig::default()).unwrap();
    assert!(quality.passed, "{quality:?}");
    assert!(quality.all_passed());
    assert_eq!(quality.validation_reprojection.unwrap().count, 180);
}

#[test]
fn quality_uses_held_out_residuals_and_scales_thresholds_at_360p() {
    for height in [720, 360, 1080] {
        let i = intrinsics(height);
        let data = dataset(i, 2.4, false, false);
        let calibration = calibrate_extrinsics(&data, &i, ExtrinsicConfig::default()).unwrap();
        assert!(
            ReprojectionStatistics::from_residuals(calibration.fit_residuals_px())
                .unwrap()
                .median_px
                < 0.2
        );
        let quality = evaluate(&calibration, &data, QualityConfig::default()).unwrap();
        assert!(!quality.passed);
        assert!(!criterion(&quality, CriterionKind::ReprojectionMedian));
        assert!(criterion(&quality, CriterionKind::ReprojectionP95));
    }
}

#[test]
fn quality_rejects_insufficient_coverage_depth_angles_and_observation_count() {
    let i = intrinsics(720);
    let data = dataset(i, 0.0, false, true);
    let calibration = calibrate_extrinsics(&data, &i, ExtrinsicConfig::default()).unwrap();
    let quality = evaluate(&calibration, &data, QualityConfig::default()).unwrap();
    assert!(!quality.passed);
    assert!(!criterion(&quality, CriterionKind::Coverage));
    assert!(!criterion(&quality, CriterionKind::DepthRange));
    assert!(!criterion(&quality, CriterionKind::ViewingAngleSpread));
    let small =
        CalibrationDataset::new(data.fit()[..3].to_vec(), data.validation()[..1].to_vec()).unwrap();
    let calibration = calibrate_extrinsics(&small, &i, ExtrinsicConfig::default()).unwrap();
    let quality = evaluate(&calibration, &small, QualityConfig::default()).unwrap();
    assert!(!criterion(&quality, CriterionKind::FitFrameCount));
    assert!(!criterion(&quality, CriterionKind::ValidationFrameCount));
}

#[test]
fn validation_api_rejects_reused_and_relabelled_frames() {
    let i = intrinsics(720);
    let one = observation(0, i, 0.0, false);
    assert!(matches!(
        CalibrationDataset::new(vec![one.clone()], vec![one.clone()]),
        Err(CalibrationError::ValidationOverlap)
    ));
    let relabelled = BoardObservation::new(
        1,
        HostTime(99),
        one.world_points().to_vec(),
        one.image_points().to_vec(),
        one.normal_world(),
    )
    .unwrap();
    assert!(matches!(
        CalibrationDataset::new(vec![one.clone()], vec![relabelled]),
        Err(CalibrationError::ValidationOverlap)
    ));
    let data = dataset(i, 0.0, false, false);
    let calibration = calibrate_extrinsics(&data, &i, ExtrinsicConfig::default()).unwrap();
    let different = dataset(i, 0.0, true, false);
    assert!(matches!(
        evaluate(&calibration, &different, QualityConfig::default()),
        Err(CalibrationError::ValidationOverlap)
    ));
}

#[test]
fn reprojection_statistics_use_interpolated_percentiles() {
    let stats = ReprojectionStatistics::from_residuals(&[0.0, 1.0, 2.0, 3.0, 4.0]).unwrap();
    assert_eq!(stats.median_px, 2.0);
    assert!((stats.p95_px - 3.8).abs() < 1e-12);
    assert!(ReprojectionStatistics::from_residuals(&[]).is_err());
    assert!(ReprojectionStatistics::from_residuals(&[f64::NAN]).is_err());
}

#[test]
fn quality_rejects_held_out_tail_errors_and_behind_camera_board() {
    let i = intrinsics(720);
    let original = dataset(i, 0.0, false, false);
    let tail_views = original
        .validation()
        .iter()
        .map(|f| {
            let mut pixels = f.image_points().to_vec();
            for n in (0..pixels.len()).step_by(5) {
                pixels[n].x += 12.0;
            }
            BoardObservation::new(
                f.id(),
                f.time(),
                f.world_points().to_vec(),
                pixels,
                f.normal_world(),
            )
            .unwrap()
        })
        .collect();
    let tail = CalibrationDataset::new(original.fit().to_vec(), tail_views).unwrap();
    let fitted = calibrate_extrinsics(&tail, &i, ExtrinsicConfig::default()).unwrap();
    let report = evaluate(&fitted, &tail, QualityConfig::default()).unwrap();
    assert!(criterion(&report, CriterionKind::ReprojectionMedian));
    assert!(!criterion(&report, CriterionKind::ReprojectionP95));
    let held_out = original.validation()[0].clone();
    let points: Vec<_> = held_out
        .world_points()
        .iter()
        .map(|p| Point3::new(p.x, p.y, p.z - 4.0))
        .collect();
    let behind = BoardObservation::new(
        held_out.id(),
        held_out.time(),
        points,
        held_out.image_points().to_vec(),
        held_out.normal_world(),
    )
    .unwrap();
    let negative = CalibrationDataset::new(original.fit().to_vec(), vec![behind]).unwrap();
    let fitted = calibrate_extrinsics(&negative, &i, ExtrinsicConfig::default()).unwrap();
    let report = evaluate(&fitted, &negative, QualityConfig::default()).unwrap();
    assert!(!criterion(&report, CriterionKind::PositiveDepth));
    assert!(report.validation_reprojection.is_none());
    assert!(!report.passed);
}

#[test]
fn quality_rejects_unstable_camera_estimates_across_temporal_subsets() {
    let i = intrinsics(720);
    let fit = (0..12)
        .map(|n| {
            observation(
                n,
                i,
                if n < 4 {
                    -12.0
                } else if n < 8 {
                    0.0
                } else {
                    12.0
                },
                false,
            )
        })
        .collect();
    let validation = (12..18).map(|n| observation(n, i, 0.0, false)).collect();
    let data = CalibrationDataset::new(fit, validation).unwrap();
    let fitting_limits = ExtrinsicConfig {
        max_frame_median_px_720: 30.0,
        max_center_deviation_m: 0.2,
        max_rotation_deviation_rad: 0.2,
        ..ExtrinsicConfig::default()
    };
    let fitted = calibrate_extrinsics(&data, &i, fitting_limits).unwrap();
    let report = evaluate(&fitted, &data, QualityConfig::default()).unwrap();
    assert!(!criterion(&report, CriterionKind::StableCenter));
    assert!(!report.passed);
}

fn contact(
    id: u32,
    world_point: Point3,
    transform: RigidTransform,
    tip: ControllerTip,
    outlier: bool,
) -> ContactPoint {
    let target = transform.transform_point(&world_point);
    let samples = (0..9)
        .map(|n| {
            let rotation = Quat::from_euler_angles(n as f64 * 0.08, -0.3, n as f64 * -0.03);
            let noise = if n == 8 && outlier {
                Vec3::new(0.2, -0.15, 0.25)
            } else {
                Vec3::new(
                    (n as f64).sin(),
                    (n as f64 * 2.0).sin(),
                    (n as f64 * 1.3).cos(),
                ) * 0.0004
            };
            Pose3 {
                position: target.coords - rotation * tip.offset_m + noise,
                rotation,
            }
        })
        .collect();
    ContactPoint {
        id,
        world_point,
        controller_samples: samples,
    }
}

fn alignment_fixture() -> (
    Vec<ContactPoint>,
    Vec<ContactPoint>,
    RigidTransform,
    ControllerTip,
) {
    let transform = RigidTransform {
        rotation: Quat::from_euler_angles(0.2, -0.5, 0.3),
        translation: Vec3::new(1.2, 0.7, -0.4),
    };
    let tip = ControllerTip {
        offset_m: Vec3::new(0.04, -0.025, 0.13),
        offset_uncertainty_m: 0.001,
    };
    let fit = [
        Point3::origin(),
        Point3::new(0.6, 0.0, 0.0),
        Point3::new(0.0, 0.5, 0.0),
        Point3::new(0.5, 0.4, 0.0),
    ]
    .into_iter()
    .enumerate()
    .map(|(n, p)| contact(n as u32, p, transform, tip, true))
    .collect();
    let validation = vec![contact(
        4,
        Point3::new(0.2, 0.15, 0.1),
        transform,
        tip,
        false,
    )];
    (fit, validation, transform, tip)
}

#[test]
fn vr_alignment_rotates_tip_offsets_rejects_sample_outliers_and_checks_holdout() {
    let (fit, validation, expected, tip) = alignment_fixture();
    let report = align_to_vr(&fit, &validation, tip, AlignmentConfig::default()).unwrap();
    assert!(report.passed);
    assert!((report.world_to_vr.translation - expected.translation).norm() < 0.001);
    assert!(report.world_to_vr.rotation.angle_to(&expected.rotation) < 0.002);
    assert!(
        report.contacts[..4]
            .iter()
            .all(|c| c.retained_samples == 8 && c.samples == 9)
    );
    assert!(
        report.contacts[..4]
            .iter()
            .all(|c| c.all_sample_spread_p95_m > 0.1)
    );
    assert!(report.validation_residuals_m[0] < 0.001);
    let p = Point3::new(0.2, 0.4, -0.3);
    assert!(
        (report
            .world_to_vr
            .inverse()
            .transform_point(&report.world_to_vr.transform_point(&p))
            - p)
            .norm()
            < 1e-12
    );
    let wrong_tip = ControllerTip {
        offset_m: Vec3::zeros(),
        ..tip
    };
    let wrong = align_to_vr(&fit, &validation, wrong_tip, AlignmentConfig::default()).unwrap();
    assert!(!wrong.passed);
}

#[test]
fn vr_alignment_rejects_collinear_points_overlap_and_bad_validation() {
    let points: Vec<_> = (0..4).map(|n| Point3::new(n as f64, 0.0, 0.0)).collect();
    assert!(matches!(
        estimate_rigid_transform(&points, &points),
        Err(CalibrationError::Degenerate)
    ));
    let (fit, mut validation, _, tip) = alignment_fixture();
    let duplicate = vec![fit[0].clone()];
    assert!(matches!(
        align_to_vr(&fit, &duplicate, tip, AlignmentConfig::default()),
        Err(CalibrationError::ValidationOverlap)
    ));
    for sample in &mut validation[0].controller_samples {
        sample.position.x += 0.04;
    }
    let report = align_to_vr(&fit, &validation, tip, AlignmentConfig::default()).unwrap();
    assert!(!report.passed);
    assert!(report.validation_residuals_m[0] > 0.035);
}

#[test]
fn kabsch_does_not_fit_scale_or_return_a_reflection() {
    let source = [
        Point3::origin(),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(0.0, 1.0, 0.0),
        Point3::new(0.0, 0.0, 1.0),
    ];
    let scaled: Vec<_> = source
        .iter()
        .map(|p| Point3::from(p.coords * 2.0))
        .collect();
    let result = estimate_rigid_transform(&source, &scaled).unwrap();
    assert!(result.residuals_m.iter().any(|r| *r > 0.3));
    let reflected: Vec<_> = source.iter().map(|p| Point3::new(-p.x, p.y, p.z)).collect();
    let result = estimate_rigid_transform(&source, &reflected).unwrap();
    assert!(
        (result
            .transform
            .rotation
            .to_rotation_matrix()
            .matrix()
            .determinant()
            - 1.0)
            .abs()
            < 1e-12
    );
    assert!(result.residuals_m.iter().any(|r| *r > 0.1));
}

fn key(index: u32) -> CameraKey {
    CameraKey {
        device: DeviceId::LOCAL,
        index,
    }
}

fn profile() -> CalibrationProfile {
    let i = intrinsics(720);
    let data = dataset(i, 0.0, false, false);
    let fitted = calibrate_extrinsics(&data, &i, ExtrinsicConfig::default()).unwrap();
    CalibrationProfile {
        method: Default::default(),
        world: Default::default(),
        vr_source: Default::default(),
        vr_anchored: None,
        body_anchored: None,
        configuration: CameraConfiguration {
            camera: key(0),
            lens_id: "lens-1".into(),
            resolution: i.size,
            crop: Crop {
                x: 0,
                y: 0,
                width: 1280,
                height: 720,
            },
            focus: FocusCondition::Locked {
                setting_id: "focus-1".into(),
            },
        },
        intrinsics: i,
        extrinsics: fitted.extrinsics(),
        quality: evaluate(&fitted, &data, QualityConfig::default()).unwrap(),
        created_at: "2026-10-07T12:00:00+09:00".into(),
    }
}

#[test]
fn profile_roundtrips_json_and_requires_recalibration_for_each_setting_mismatch() {
    let p = profile();
    let restored = CalibrationProfile::from_json(&p.to_json().unwrap()).unwrap();
    assert_eq!(restored.configuration, p.configuration);
    assert_eq!(restored.intrinsics, p.intrinsics);
    assert_eq!(restored.quality, p.quality);
    assert_eq!(restored.created_at, p.created_at);
    assert!((restored.extrinsics.translation - p.extrinsics.translation).norm() < 1e-12);
    assert!(
        restored
            .extrinsics
            .rotation
            .angle_to(&p.extrinsics.rotation)
            < 1e-12
    );
    assert!(p.check_current(&p.configuration).is_ok());
    let mut changes = Vec::new();
    let mut current = p.configuration.clone();
    current.camera = key(1);
    changes.push((current, ProfileMismatch::Device));
    let mut current = p.configuration.clone();
    current.lens_id = "lens-2".into();
    changes.push((current, ProfileMismatch::Lens));
    let mut current = p.configuration.clone();
    current.resolution.height = 360;
    changes.push((current, ProfileMismatch::Resolution));
    let mut current = p.configuration.clone();
    current.crop.x = 1;
    changes.push((current, ProfileMismatch::Crop));
    let mut current = p.configuration.clone();
    current.focus = FocusCondition::Locked {
        setting_id: "focus-2".into(),
    };
    changes.push((current, ProfileMismatch::Focus));
    for (current, expected) in changes {
        assert!(p.check_current(&current).unwrap_err().contains(&expected));
    }
    let mut invalid = p.clone();
    invalid.created_at = "2026-02-30T12:00:00Z".into();
    assert!(invalid.validate().is_err());
    invalid.created_at = "2024-02-29T12:00:00.123Z".into();
    assert!(invalid.validate().is_ok());
    invalid.created_at = "2026-10-07T12:00:00.Z".into();
    assert!(invalid.validate().is_err());
    invalid.created_at = p.created_at.clone();
    invalid.configuration.focus = FocusCondition::Auto;
    assert!(invalid.validate().is_ok());
    assert!(
        invalid
            .check_current(&p.configuration)
            .unwrap_err()
            .contains(&ProfileMismatch::Focus)
    );
    invalid.configuration.focus = FocusCondition::Unknown;
    assert!(invalid.validate().is_err());
    invalid.configuration = p.configuration.clone();
    invalid.quality.criteria.clear();
    assert!(invalid.validate().is_err());
    assert!(CalibrationProfile::from_json("{}").is_err());
}

fn monitor_reference(i: Intrinsics, pose: Extrinsics, shift: f64) -> IndependentSkeleton {
    let points: Vec<_> = (0..15)
        .map(|n| {
            Point3::new(
                (n % 3) as f64 * 0.35 - 0.35,
                (n / 3) as f64 * 0.25 - 0.5,
                (n % 2) as f64 * 0.3,
            )
        })
        .collect();
    let mut pixels = project(&points, i, pose, 0.1);
    for p in &mut pixels {
        p.x += shift;
    }
    IndependentSkeleton {
        contributing_cameras: vec![key(1), key(2)],
        world_points: points,
        image_points: pixels,
    }
}

#[test]
fn monitor_detects_synthetic_two_centimetre_and_two_degree_camera_moves() {
    let i = intrinsics(720);
    let nominal = Extrinsics {
        rotation: Quat::identity(),
        translation: Vec3::new(0.0, 0.0, 2.5),
    };
    let model = CameraModel {
        intrinsics: i,
        extrinsics: nominal,
    };
    let turned = Quat::from_euler_angles(0.0, 2.0_f64.to_radians(), 0.0);
    for moved in [
        Extrinsics {
            translation: nominal.translation + Vec3::new(0.02, 0.0, 0.0),
            ..nominal
        },
        Extrinsics {
            rotation: turned,
            translation: -(turned * nominal.center().coords),
        },
        Extrinsics {
            rotation: turned,
            translation: -(turned * (nominal.center().coords + Vec3::new(0.02, 0.0, 0.0))),
        },
    ] {
        let mut monitor = RecalibrationMonitor::new(key(0), MonitorConfig::default()).unwrap();
        for _ in 0..20 {
            assert_eq!(
                monitor
                    .observe(&model, &monitor_reference(i, nominal, 0.0))
                    .unwrap()
                    .status,
                MonitorStatus::Stable
            );
        }
        let reference = monitor_reference(i, moved, 0.0);
        for _ in 0..20 {
            monitor.observe(&model, &reference).unwrap();
        }
        assert_eq!(
            monitor.observe(&model, &reference).unwrap().status,
            MonitorStatus::GeometryChanged
        );
        assert_eq!(
            monitor
                .observe(&model, &monitor_reference(i, nominal, 0.0))
                .unwrap()
                .status,
            MonitorStatus::GeometryChanged
        );
        monitor.reset_after_recalibration();
        assert_eq!(
            monitor
                .observe(&model, &monitor_reference(i, nominal, 0.0))
                .unwrap()
                .status,
            MonitorStatus::Stable
        );
    }
}

#[test]
fn monitor_ignores_isolated_frame_spikes_and_rejects_self_validation() {
    let i = intrinsics(720);
    let pose = known_pose();
    let model = CameraModel {
        intrinsics: i,
        extrinsics: pose,
    };
    let mut monitor = RecalibrationMonitor::new(key(0), MonitorConfig::default()).unwrap();
    let normal = monitor_reference(i, pose, 0.0);
    let spike = monitor_reference(i, pose, 200.0);
    assert_eq!(
        monitor.observe(&model, &spike).unwrap().status,
        MonitorStatus::SporadicOutlier
    );
    for _ in 0..30 {
        assert_eq!(
            monitor.observe(&model, &normal).unwrap().status,
            MonitorStatus::Stable
        );
    }
    for n in 0..50 {
        let result = monitor
            .observe(&model, if n % 5 == 0 { &spike } else { &normal })
            .unwrap();
        assert_ne!(result.status, MonitorStatus::GeometryChanged);
    }
    let mut circular = normal;
    circular.contributing_cameras.push(key(0));
    assert!(matches!(
        monitor.observe(&model, &circular),
        Err(CalibrationError::ValidationOverlap)
    ));
}
