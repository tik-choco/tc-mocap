use mocap_calibration::{
    CalibrationError,
    backend::IntrinsicView,
    intrinsic::{IntrinsicConfig, fit_intrinsics},
};
use mocap_core::{ImageSize, Point3};
use nalgebra::Vector2;
use serde::Deserialize;

#[derive(Deserialize)]
struct Parameters {
    fx: f64,
    fy: f64,
    cx: f64,
    cy: f64,
    rms_px: Option<f64>,
}
#[derive(Deserialize)]
struct View {
    points: Vec<[f64; 3]>,
    pixels: Vec<[f64; 2]>,
}
#[derive(Deserialize)]
struct Fixture {
    size: ImageSize,
    fix_k3: bool,
    truth: Parameters,
    opencv: Parameters,
    views: Vec<View>,
}

fn fixture(text: &str) -> (Fixture, Vec<IntrinsicView>) {
    let f: Fixture = serde_json::from_str(text).unwrap();
    let views = f
        .views
        .iter()
        .map(|v| IntrinsicView {
            size: f.size,
            model_points: v.points.iter().map(|p| Point3::from(*p)).collect(),
            image_points: v.pixels.iter().map(|p| Vector2::from(*p)).collect(),
        })
        .collect();
    (f, views)
}

#[test]
fn normalized_zhang_and_bundle_fit_match_opencv_and_truth() {
    for (name, text) in [
        ("pinhole", include_str!("fixtures/intrinsic_pinhole.json")),
        ("brown", include_str!("fixtures/intrinsic_brown.json")),
        ("hd", include_str!("fixtures/intrinsic_hd.json")),
    ] {
        let (f, views) = fixture(text);
        let r = fit_intrinsics(
            &views,
            IntrinsicConfig {
                fix_k3: Some(f.fix_k3),
                ..Default::default()
            },
        )
        .unwrap();
        let i = r.intrinsics;
        println!(
            "{name}: fx={:.6}, fy={:.6}, cx={:.6}, cy={:.6}, RMS={:.8}, OpenCV RMS={:.8}, iterations={}, std={:?}",
            i.fx,
            i.fy,
            i.cx,
            i.cy,
            r.rms_px,
            f.opencv.rms_px.unwrap(),
            r.iterations,
            r.parameter_std_deviations
        );
        for p in [&f.truth, &f.opencv] {
            assert!((i.fx / p.fx - 1.0).abs() < 0.005, "{name}: fx");
            assert!((i.fy / p.fy - 1.0).abs() < 0.005, "{name}: fy");
            assert!((i.cx - p.cx).abs() < 2.0, "{name}: cx");
            assert!((i.cy - p.cy).abs() < 2.0, "{name}: cy");
        }
        assert!((r.rms_px - f.opencv.rms_px.unwrap()).abs() < 0.05);
        assert_eq!(r.k3_fixed, f.fix_k3);
        assert!(
            r.parameter_std_deviations[..8]
                .iter()
                .all(|s| s.is_finite() && *s > 0.0)
        );
        assert_eq!(r.per_view_residuals_px.len(), views.len());
    }
}

#[test]
fn too_few_corners_and_front_parallel_views_are_degenerate() {
    let (_, mut views) = fixture(include_str!("fixtures/intrinsic_pinhole.json"));
    views[0].model_points.truncate(3);
    views[0].image_points.truncate(3);
    assert!(matches!(
        fit_intrinsics(&views, Default::default()),
        Err(CalibrationError::Degenerate)
    ));
    let size = ImageSize {
        width: 1280,
        height: 720,
    };
    let views: Vec<_> = (0..16)
        .map(|n| {
            let points: Vec<_> = (0..6)
                .flat_map(|y| {
                    (0..8).map(move |x| Point3::new(x as f64 * 0.05, y as f64 * 0.05, 0.0))
                })
                .collect();
            let image_points = points
                .iter()
                .map(|p| {
                    Vector2::new(
                        500.0 + p.x * 800.0 / (1.0 + n as f64 * 0.1),
                        300.0 + p.y * 800.0 / (1.0 + n as f64 * 0.1),
                    )
                })
                .collect();
            IntrinsicView {
                size,
                model_points: points,
                image_points,
            }
        })
        .collect();
    assert!(matches!(
        fit_intrinsics(&views, Default::default()),
        Err(CalibrationError::Degenerate)
    ));
}

#[test]
fn huber_limits_the_effect_of_bad_points() {
    let (f, mut views) = fixture(include_str!("fixtures/intrinsic_brown.json"));
    for (n, v) in views.iter_mut().enumerate() {
        v.image_points[n % v.model_points.len()] += Vector2::new(15.0, -10.0);
    }
    let r = fit_intrinsics(
        &views,
        IntrinsicConfig {
            fix_k3: Some(false),
            ..Default::default()
        },
    )
    .unwrap();
    assert!((r.intrinsics.fx / f.truth.fx - 1.0).abs() < 0.005);
    assert!((r.intrinsics.fy / f.truth.fy - 1.0).abs() < 0.005);
    assert!((r.intrinsics.cx - f.truth.cx).abs() < 2.0);
    assert!((r.intrinsics.cy - f.truth.cy).abs() < 2.0);
}

#[test]
fn backend_wrapper_preserves_api_and_defaults_to_fixed_k3_for_few_views() {
    use mocap_calibration::{CalibrationBackend, RustBackend};
    let (_, views) = fixture(include_str!("fixtures/intrinsic_pinhole.json"));
    let i = RustBackend.calibrate_intrinsics(&views).unwrap();
    assert_eq!(i.distortion.k3, 0.0);
    assert!((i.fx / 900.0 - 1.0).abs() < 0.005);
    let mut invalid = views.clone();
    invalid[0].image_points[0].x = f64::NAN;
    assert!(matches!(
        fit_intrinsics(&invalid, Default::default()),
        Err(CalibrationError::InvalidInput(_))
    ));
    let mut four = views[..3].to_vec();
    for v in &mut four {
        v.model_points.truncate(4);
        v.image_points.truncate(4);
    }
    assert!(
        fit_intrinsics(
            &four,
            IntrinsicConfig {
                min_corners: 4,
                ..Default::default()
            }
        )
        .is_err()
    );
}
