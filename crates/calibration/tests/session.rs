use mocap_calibration::{
    CalibrationError,
    board::Board,
    profile::{Crop, FocusCondition},
    session::{CalibrationSession, SessionConfig, SessionHint, ViewDecision, board_point_to_world},
};
use mocap_core::{
    CameraKey, CameraModel, DeviceId, Distortion, Extrinsics, HostTime, ImageSize, Intrinsics,
    Mat3, Point3, Quat, Vec3,
};

fn board() -> Board {
    Board {
        squares_x: 9,
        squares_y: 7,
        square_size_m: 0.065,
        marker_size_m: 0.045,
        board_id: "floor-board".into(),
    }
}
fn intrinsics() -> Intrinsics {
    Intrinsics {
        size: ImageSize {
            width: 1280,
            height: 720,
        },
        fx: 900.0,
        fy: 910.0,
        cx: 637.0,
        cy: 357.0,
        distortion: Distortion {
            k1: -0.12,
            k2: 0.035,
            p1: 0.001,
            p2: -0.0008,
            k3: 0.0,
        },
        revision: 1,
    }
}
fn session() -> CalibrationSession {
    CalibrationSession::new(
        CameraKey {
            device: DeviceId::LOCAL,
            index: 0,
        },
        board(),
        intrinsics().size,
        FocusCondition::Auto,
        SessionConfig::new(
            "lens-1".into(),
            Crop {
                x: 0,
                y: 0,
                width: 1280,
                height: 720,
            },
        ),
    )
    .unwrap()
}
fn corners(pose: Extrinsics, n: usize, noise: f64) -> Vec<(u32, f64, f64)> {
    let c = CameraModel {
        intrinsics: intrinsics(),
        extrinsics: pose,
    };
    board()
        .corners()
        .unwrap()
        .iter()
        .map(|p| {
            let pixel = c.project(&p.position).unwrap();
            let phase = (p.id as usize * 17 + n * 31) as f64;
            (
                p.id,
                pixel.x + phase.sin() * noise,
                pixel.y + (phase * 1.73).cos() * noise,
            )
        })
        .collect()
}
fn pose(n: usize, flat: bool, corner_only: bool) -> Extrinsics {
    let angle = n as f64 * 2.399;
    let rotation = if flat {
        Quat::identity()
    } else {
        Quat::from_euler_angles(
            angle.sin() * 0.55,
            (angle * 1.71).cos() * 0.55,
            angle.cos() * 0.12,
        )
    };
    let depth = 1.15 + (n % 5) as f64 * 0.15;
    let offset = if corner_only {
        Vec3::new(-0.48 * depth, -0.27 * depth, depth * 3.0)
    } else {
        Vec3::new(
            angle.cos() * 0.4 * depth,
            (angle * 1.2).sin() * 0.21 * depth,
            depth,
        )
    };
    Extrinsics {
        rotation,
        translation: offset - rotation * Vec3::new(0.2925, 0.2275, 0.0),
    }
}
fn wave(s: &mut CalibrationSession, flat: bool, corner_only: bool) {
    for n in 0..64 {
        let pixels = corners(pose(n, flat, corner_only), n, if flat { 0.0 } else { 0.12 });
        let decision = s.push_view(HostTime::from_secs_f64(n as f64 * 0.3), &pixels);
        assert!(!matches!(decision, ViewDecision::InvalidCorners), "n={n}");
    }
}

#[test]
fn waved_board_fits_then_four_floor_stills_produce_a_valid_auto_profile() {
    let mut s = session();
    assert!(s.begin_world_capture().is_err());
    wave(&mut s, false, false);
    let progress = s.progress();
    println!("session: {progress:?}");
    assert!(progress.ready_for_intrinsics);
    assert_eq!(progress.hint, SessionHint::Ready);
    let result = s.fit_intrinsics().unwrap();
    assert!((result.intrinsics.fx / 900.0 - 1.0).abs() < 0.005);
    assert!((result.intrinsics.fy / 910.0 - 1.0).abs() < 0.005);
    assert!((result.intrinsics.cx - 637.0).abs() < 2.0);
    assert!(result.validation_reprojection.unwrap().p95_px < 0.5);
    s.begin_world_capture().unwrap();
    let board_pose = Extrinsics {
        rotation: Quat::from_euler_angles(0.5, -0.2, 0.07),
        translation: Vec3::new(-0.27, -0.2, 1.6),
    };
    assert!(s.finish("2026-10-07T12:00:00Z".into()).is_err());
    for n in 0..4 {
        assert!(matches!(
            s.push_world_view(
                HostTime::from_secs_f64(30.0 + n as f64 * 0.4),
                &corners(board_pose, n, 0.12)
            ),
            ViewDecision::Accepted { .. }
        ));
        if n < 3 {
            assert!(s.finish("2026-10-07T12:00:00Z".into()).is_err());
        }
    }
    let profile = s.finish("2026-10-07T12:00:00Z".into()).unwrap();
    profile.validate().unwrap();
    assert_eq!(profile.configuration.focus, FocusCondition::Auto);
    let world_from_board = Mat3::new(1.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, 1.0, 0.0);
    let expected = board_pose.rotation * Quat::from_matrix(&world_from_board).inverse();
    assert!(profile.extrinsics.rotation.angle_to(&expected) < 0.01);
    assert!((profile.extrinsics.translation - board_pose.translation).norm() < 0.01);
    assert!(profile.extrinsics.center().y > 0.0);
    for point in board().corners().unwrap() {
        let world = board_point_to_world(point.position);
        assert_eq!(world.y, 0.0);
        let actual = profile.extrinsics.world_to_camera(&world);
        let expected = board_pose.world_to_camera(&point.position);
        assert!((actual - expected).norm() < 0.01);
    }
    let restored =
        mocap_calibration::profile::CalibrationProfile::from_json(&profile.to_json().unwrap())
            .unwrap();
    assert_eq!(restored.configuration, profile.configuration);
    let json = serde_json::to_string(&s.progress()).unwrap();
    assert!(!json.contains("pixels") && !json.contains("lens-1"));
}

#[test]
fn flat_or_localized_sessions_never_become_ready() {
    for (flat, localized) in [(true, false), (false, true)] {
        let mut s = session();
        wave(&mut s, flat, localized);
        println!(
            "degenerate flat={flat} localized={localized}: {:?}",
            s.progress()
        );
        assert!(!s.progress().ready_for_intrinsics);
        assert!(matches!(
            s.fit_intrinsics(),
            Err(CalibrationError::Degenerate)
        ));
        if flat {
            let points: Vec<_> = board()
                .corners()
                .unwrap()
                .into_iter()
                .map(|c| c.position)
                .collect();
            let views: Vec<_> = (0..32)
                .map(|n| mocap_calibration::backend::IntrinsicView {
                    size: intrinsics().size,
                    model_points: points.clone(),
                    image_points: corners(pose(n, true, false), n, 0.0)
                        .into_iter()
                        .map(|(_, u, v)| nalgebra::Vector2::new(u, v))
                        .collect(),
                })
                .collect();
            let error = mocap_calibration::intrinsic::fit_intrinsics(&views, Default::default())
                .unwrap_err();
            assert!(matches!(error, CalibrationError::Degenerate), "{error:?}");
        }
    }
}

#[test]
fn views_are_bounded_checked_spaced_and_duplicates_are_excluded() {
    let mut s = session();
    let pixels = corners(pose(0, false, false), 0, 0.0);
    assert_eq!(
        s.push_world_view(HostTime(0), &pixels),
        ViewDecision::WrongStage
    );
    assert_eq!(
        s.push_view(HostTime(0), &pixels),
        ViewDecision::Accepted { validation: false }
    );
    assert_eq!(s.push_view(HostTime(1), &pixels), ViewDecision::RateLimited);
    assert_eq!(
        s.push_view(HostTime::from_secs_f64(0.3), &pixels),
        ViewDecision::Duplicate
    );
    let mut bad = pixels.clone();
    bad[0].1 = f64::NAN;
    assert_eq!(
        s.push_view(HostTime::from_secs_f64(0.6), &bad),
        ViewDecision::InvalidCorners
    );
    bad = pixels.clone();
    bad[1].0 = bad[0].0;
    assert_eq!(
        s.push_view(HostTime::from_secs_f64(0.9), &bad),
        ViewDecision::InvalidCorners
    );
    assert_eq!(
        s.push_view(HostTime::from_secs_f64(1.2), &pixels[..3]),
        ViewDecision::TooFewCorners
    );
    assert_eq!(
        s.push_view(HostTime(i64::MIN), &pixels),
        ViewDecision::RateLimited
    );
    assert_eq!(s.progress().kept_fit_views, 1);
    assert_eq!(
        board_point_to_world(Point3::new(1.0, 2.0, -3.0)),
        Point3::new(1.0, 3.0, 2.0)
    );
}

#[test]
fn world_motion_and_relabelled_identical_stills_are_rejected() {
    let mut s = session();
    wave(&mut s, false, false);
    s.fit_intrinsics().unwrap();
    s.begin_world_capture().unwrap();
    let p = pose(2, false, false);
    let still = corners(p, 0, 0.0);
    assert!(matches!(
        s.push_world_view(HostTime::from_secs_f64(30.0), &still),
        ViewDecision::Accepted { .. }
    ));
    assert_eq!(
        s.push_world_view(HostTime::from_secs_f64(30.3), &still),
        ViewDecision::Duplicate
    );
    let mut moved = p;
    moved.translation.x += 0.02;
    assert_eq!(
        s.push_world_view(HostTime::from_secs_f64(30.6), &corners(moved, 2, 0.1)),
        ViewDecision::HoldStill
    );
    assert_eq!(s.progress().world_stills, 1);
    assert_eq!(s.progress().hint, SessionHint::HoldStill);
}

#[test]
fn validation_noise_cannot_be_hidden_by_good_fit_views() {
    let mut s = session();
    for n in 0..32 {
        let mut pixels = corners(pose(n, false, false), n, 0.12);
        if n % 4 == 3 {
            for (k, c) in pixels.iter_mut().enumerate() {
                c.1 += if k % 2 == 0 { 12.0 } else { -12.0 };
                c.2 += if k % 3 == 0 { 9.0 } else { -9.0 };
            }
        }
        assert!(matches!(
            s.push_view(HostTime::from_secs_f64(n as f64 * 0.3), &pixels),
            ViewDecision::Accepted { .. }
        ));
    }
    assert!(s.progress().ready_for_intrinsics);
    assert!(s.fit_intrinsics().is_err());
    assert!(s.begin_world_capture().is_err());
}
