use super::*;
use serde::Deserialize;

// Synthetic seed 20261007, cases previously rejected by the Rust solver.
// Pixels and reference poses use OpenCV 4.12 ITERATIVE; no hardware data.
#[derive(Deserialize)]
struct RegressionCase {
    case: usize,
    intrinsics: Intrinsics,
    model_points: Vec<Point3>,
    image_points: Vec<Vector2<f64>>,
    rotation_vector: Vec3,
    translation: Vec3,
}

fn cases() -> Vec<RegressionCase> {
    serde_json::from_str(include_str!("regression_cases.json")).expect("synthetic fixtures")
}

fn reference(case: &RegressionCase) -> Extrinsics {
    Extrinsics {
        rotation: Quat::from_scaled_axis(case.rotation_vector),
        translation: case.translation,
    }
}

#[test]
fn noisy_planar_and_spatial_crosscheck_regressions() {
    for case in cases() {
        let result =
            solve_pnp_with_residuals(&case.model_points, &case.image_points, &case.intrinsics)
                .unwrap_or_else(|error| panic!("case {}: {error}", case.case));
        let expected = reference(&case);
        assert!(
            result.extrinsics.rotation.angle_to(&expected.rotation) < 1e-7,
            "case {}",
            case.case
        );
        assert!(
            (result.extrinsics.translation - expected.translation).norm() < 1e-7,
            "case {}",
            case.case
        );
        assert_eq!(result.residuals_px.len(), case.model_points.len());
        assert!(
            case.model_points
                .iter()
                .all(|p| result.extrinsics.world_to_camera(p).z > 0.0)
        );
        let reference_residuals = residual_vector(
            &case.model_points,
            &case.image_points,
            &case.intrinsics,
            expected,
        )
        .expect("reference projection");
        let cost: f64 = result.residuals_px.iter().map(|r| r * r).sum();
        assert!(
            cost <= reference_residuals.norm_squared() + 1e-9,
            "case {}",
            case.case
        );
    }
}

#[test]
fn refinement_at_a_noisy_optimum_does_not_require_a_cost_decrease() {
    for case in cases() {
        let expected = reference(&case);
        let result = refine_pose(
            &case.model_points,
            &case.image_points,
            &case.intrinsics,
            expected,
        )
        .unwrap_or_else(|error| panic!("case {}: {error}", case.case));
        assert!(result.extrinsics.rotation.angle_to(&expected.rotation) < 1e-7);
        assert!((result.extrinsics.translation - expected.translation).norm() < 1e-7);
    }
}

#[test]
fn tiny_but_resolvable_noiseless_corrections_are_still_refined() {
    let case = cases().remove(0);
    let expected = reference(&case);
    let camera = CameraModel {
        intrinsics: case.intrinsics,
        extrinsics: expected,
    };
    let pixels: Vec<_> = case
        .model_points
        .iter()
        .map(|p| camera.project(p).expect("positive depth"))
        .collect();
    let initial = increment(
        expected,
        &SVector::<f64, 6>::new(5e-9, -3e-9, 4e-9, 1e-8, -2e-8, 1e-8),
    );
    let result = refine_pose(&case.model_points, &pixels, &case.intrinsics, initial)
        .expect("noiseless refinement");
    assert!(result.extrinsics.rotation.angle_to(&expected.rotation) < 1e-11);
    assert!((result.extrinsics.translation - expected.translation).norm() < 1e-11);
    assert!(result.residuals_px.iter().all(|r| *r < 1e-9));
}

#[test]
fn rejects_all_crosscheck_degenerate_and_unsupported_inputs() {
    let intrinsics = cases().remove(0).intrinsics;
    let square = vec![
        Point3::new(-0.2, -0.2, 0.0),
        Point3::new(0.2, -0.2, 0.0),
        Point3::new(0.2, 0.2, 0.0),
        Point3::new(-0.2, 0.2, 0.0),
    ];
    let camera = CameraModel {
        intrinsics,
        extrinsics: Extrinsics {
            rotation: Quat::identity(),
            translation: Vec3::new(0.0, 0.0, 2.0),
        },
    };
    let inputs = [
        (0..8)
            .map(|n| Point3::new(n as f64 * 0.1, 0.0, 0.0))
            .collect(),
        vec![Point3::origin(); 8],
        square[..3].to_vec(),
        vec![
            Point3::origin(),
            Point3::new(0.2, 0.0, 0.0),
            Point3::new(0.0, 0.2, 0.0),
            Point3::new(0.0, 0.0, 0.2),
        ],
    ];
    for points in inputs {
        let pixels: Vec<_> = points
            .iter()
            .map(|p| camera.project(p).expect("positive depth"))
            .collect();
        assert!(solve_pnp(&points, &pixels, &intrinsics).is_err());
    }
    assert!(matches!(
        solve_pnp(&square, &[Vector2::new(640.0, 360.0); 4], &intrinsics),
        Err(CalibrationError::Degenerate)
    ));
}
