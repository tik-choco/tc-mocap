//! Deterministic synthetic experiments, not camera or VR hardware validation.
//! The primary fixture is model-exact: project the 3D head midpoint, then split
//! its pixels into ears. The separately projected-ear experiment below measures
//! the mismatch between that approximation and a finite-width rotating head.

use mocap_calibration::vr_anchored::{
    CalibrationConfidence, VrAnchoredCalibration, VrAnchoredConfig, VrAnchoredError,
    VrAnchoredGate, VrAnchoredHint, VrAnchoredReport,
};
use mocap_core::{
    CameraKey, CameraModel, DeviceId, Distortion, Extrinsics, HostTime, ImageSize, Intrinsics,
    Joint, Mat3, Point3, Pose3, Quat, Vec3, VrDevice, VrPoseSample,
};
use nalgebra::Vector2;

const DEVICES: [VrDevice; 3] = [VrDevice::Head, VrDevice::LeftWrist, VrDevice::RightWrist];
const LAGS: [f64; 3] = [0.045, 0.033, 0.061];
const DURATION: f64 = 36.0;
const CAMERA_HZ: f64 = 20.0;

fn key(index: usize) -> CameraKey {
    CameraKey {
        device: DeviceId::LOCAL,
        index: index as u32,
    }
}

fn offsets() -> [Vec3; 3] {
    [
        Vec3::new(0.025, -0.07, 0.09),
        Vec3::new(0.03, -0.04, 0.07),
        Vec3::new(-0.025, -0.035, 0.075),
    ]
}

#[derive(Clone, Copy, Default)]
enum Motion {
    #[default]
    Rich,
    Centre,
    Planar,
    SingleDepth,
    FixedWrists,
    ConstantVelocity,
    ConstantTwist,
    Periodic,
}

fn device_pose(t: f64, d: usize, motion: Motion) -> Pose3 {
    let phase = d as f64 * 1.3;
    let base = Vec3::new(1.15 * (0.71 * t).sin(), 0.0, 1.15 * (0.53 * t + 0.3).sin());
    let position = if d == 0 {
        base + Vec3::new(0.0, 1.65 + 0.2 * (0.91 * t).sin(), 0.0)
    } else {
        base + Vec3::new(
            if d == 1 { -0.45 } else { 0.45 } + 0.36 * (1.13 * t + phase).sin(),
            1.1 + 0.8 * (0.87 * t + phase).sin(),
            0.3 * (1.31 * t + phase).cos(),
        )
    };
    let swing = if d == 0 { 0.6 } else { 1.1 };
    let mut pose = Pose3 {
        position,
        rotation: Quat::from_euler_angles(
            swing * (1.07 * t + phase).sin(),
            swing * (0.79 * t + phase).cos(),
            swing * (1.37 * t + phase).sin(),
        ),
    };
    match motion {
        Motion::Rich => {}
        Motion::Centre => {
            pose.position = Vec3::new(0.02 * t.sin(), 1.3 + d as f64 * 0.04, 0.02 * t.cos());
        }
        Motion::Planar => {
            // The visual target, rather than just the device origin, is planar.
            pose.position.z = -(pose.rotation * offsets()[d]).z;
        }
        Motion::SingleDepth => {
            let optical = camera(0).extrinsics;
            let normal = optical.rotation.inverse() * Vec3::z();
            let point = Point3::from(pose.position + pose.rotation * offsets()[d]);
            pose.position -= normal * (optical.world_to_camera(&point).z - 3.0);
        }
        Motion::FixedWrists if d != 0 => {
            pose.rotation = Quat::identity();
        }
        Motion::ConstantVelocity => {
            pose.rotation = Quat::identity();
            pose.position = Vec3::new(-0.9 + 0.05 * t, 1.1 + d as f64 * 0.2, 0.1 * d as f64);
        }
        Motion::ConstantTwist => {
            // A common screw trajectory admits an exact camera/time tradeoff.
            // Independent device rotations are deliberately rich; true local
            // offsets are zero, so these rotations cannot identify the lag.
            let start = Vec3::new(0.9 + d as f64 * 0.12, 0.8 + d as f64 * 0.25, d as f64 * 0.3);
            pose.position = Quat::from_axis_angle(&Vec3::y_axis(), 0.45 * t) * start
                + Vec3::new(0.0, 0.018 * t, 0.0);
        }
        Motion::Periodic => {
            // Deliberately fast synthetic motion isolates distant time aliases.
            // All translation and orientation harmonics repeat every 160ms.
            let a = std::f64::consts::TAU * t / 0.160;
            pose.position = Vec3::new(
                1.15 * (a + phase).sin(),
                if d == 0 {
                    1.65 + 0.25 * (3.0 * a + phase).sin()
                } else {
                    1.1 + 0.8 * (3.0 * a + phase).sin()
                },
                1.15 * (2.0 * a + phase + 0.3).sin(),
            );
            pose.rotation = Quat::from_euler_angles(
                swing * (a + phase).sin(),
                swing * (2.0 * a + phase).cos(),
                swing * (3.0 * a + phase).sin(),
            );
        }
        Motion::FixedWrists => {}
    }
    pose
}

fn target(t: f64, d: usize, motion: Motion) -> Point3 {
    let pose = device_pose(t, d, motion);
    let offset = if matches!(motion, Motion::ConstantTwist) {
        Vec3::zeros()
    } else {
        offsets()[d]
    };
    Point3::from(pose.position + pose.rotation * offset)
}

fn camera(index: usize) -> CameraModel {
    let center = [
        Vec3::new(0.0, 1.4, 3.4),
        Vec3::new(3.3, 1.65, 0.2),
        Vec3::new(-2.5, 1.25, -2.5),
    ][index];
    let forward = (Vec3::new(0.0, 1.15, 0.0) - center).normalize();
    let right = forward.cross(&Vec3::y()).normalize();
    let down = forward.cross(&right);
    let world_from_camera = Quat::from_matrix(&Mat3::from_columns(&[right, down, forward]));
    let scale = if index == 1 { 1.5 } else { 1.0 };
    let f = [770.0, 790.0, 750.0][index] * scale;
    CameraModel {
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
                ..Distortion::default()
            },
            revision: 1,
        },
        extrinsics: Extrinsics {
            rotation: world_from_camera.inverse(),
            translation: -(world_from_camera.inverse() * center),
        },
    }
}

// Fixed PRNG and Box-Muller keep the test independent of external RNG versions.
struct Noise(u64);
impl Noise {
    fn uniform(&mut self) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        ((self.0 >> 11) as f64 + 0.5) / (1_u64 << 53) as f64
    }
    fn gaussian(&mut self) -> Vector2<f64> {
        let r = (-2.0 * self.uniform().ln()).sqrt();
        let a = std::f64::consts::TAU * self.uniform();
        Vector2::new(r * a.cos(), r * a.sin())
    }
}

#[derive(Clone)]
struct Frame {
    time: f64,
    pixels: [Option<Vector2<f64>>; 3],
}

#[derive(Clone)]
struct Fixture {
    models: Vec<CameraModel>,
    frames: Vec<Vec<Frame>>,
    motion: Motion,
    separate_ears: bool,
}

impl Fixture {
    fn new(
        cameras: usize,
        sigma_px: f64,
        motion: Motion,
        separate_ears: bool,
        corrupt: bool,
    ) -> Self {
        let models: Vec<_> = (0..cameras).map(camera).collect();
        Self::with_models(models, sigma_px, motion, separate_ears, corrupt)
    }

    fn with_models(
        models: Vec<CameraModel>,
        sigma_px: f64,
        motion: Motion,
        separate_ears: bool,
        corrupt: bool,
    ) -> Self {
        let mut noise = Noise(0x362f_410a_9e23_117b);
        let mut frames = Vec::new();
        for (c, model) in models.iter().enumerate() {
            let mut stream = Vec::new();
            for n in 0..=(DURATION * CAMERA_HZ) as usize {
                let t = 1.0 + n as f64 / CAMERA_HZ;
                let mut pixels = std::array::from_fn(|d| {
                    let midpoint = target(t, d, motion);
                    let mut p = if separate_ears && d == 0 {
                        let axis = device_pose(t, d, motion).rotation * Vec3::new(0.09, 0.0, 0.0);
                        (model.project(&(midpoint + axis))? + model.project(&(midpoint - axis))?)
                            * 0.5
                    } else {
                        model.project(&midpoint)?
                    };
                    p += noise.gaussian() * sigma_px;
                    if corrupt && noise.uniform() < 0.03 {
                        p += Vector2::new(
                            35.0 * (1.7 * t + d as f64).cos(),
                            35.0 * (2.3 * t + c as f64).sin(),
                        );
                    }
                    if corrupt && (n + c * 7 + d * 13) % 43 == 0 {
                        return None;
                    }
                    let size = model.intrinsics.size;
                    (p.x > 9.0
                        && p.x < f64::from(size.width) - 9.0
                        && p.y > 2.0
                        && p.y < f64::from(size.height) - 2.0)
                        .then_some(p)
                });
                // Sparse labelled wrist swaps, retained in all validation data.
                if corrupt && (n + c * 29) % 157 == 31 {
                    pixels.swap(1, 2);
                }
                stream.push(Frame { time: t, pixels });
            }
            frames.push(stream);
        }
        Self {
            models,
            frames,
            motion,
            separate_ears,
        }
    }

    fn compact(mut self) -> Self {
        for frames in &mut self.frames {
            let last = frames.len() - 1;
            // About 60 training points/device and >40 holdout points/device.
            // Keep the collection endpoints, independent of missing detections.
            let mut index = 0;
            frames.retain(|f| {
                let keep = index == last || index % if f.time < 27.0 { 8 } else { 3 } == 0;
                index += 1;
                keep
            });
        }
        self
    }

    fn wrist_jitter(mut self) -> Self {
        let mut rng = Noise(0x9a32_bf12_11ab_9023);
        let knots: Vec<[Vec3; 2]> = (0..80)
            .map(|_| {
                std::array::from_fn(|_| Vec3::from_fn(|_, _| (rng.uniform() * 2.0 - 1.0) * 0.012))
            })
            .collect();
        // Shared physical, non-rigid displacement across cameras. Slow random
        // knots every 500 ms plus independent 3 mm sample variation per axis.
        let jitter: Vec<[Vec3; 2]> = (0..=(DURATION * CAMERA_HZ) as usize)
            .map(|n| {
                let t = 1.0 + n as f64 / CAMERA_HZ;
                let k = (t * 2.0) as usize;
                std::array::from_fn(|d| {
                    knots[k][d].lerp(&knots[k + 1][d], t * 2.0 - k as f64)
                        + Vec3::from_fn(|_, _| (rng.uniform() * 2.0 - 1.0) * 0.003)
                })
            })
            .collect();
        for (c, frames) in self.frames.iter_mut().enumerate() {
            for (n, frame) in frames.iter_mut().enumerate() {
                for d in 1..3 {
                    if let Some(pixel) = &mut frame.pixels[d] {
                        let truth = target(frame.time, d, self.motion);
                        let displacement =
                            device_pose(frame.time, d, self.motion).rotation * jitter[n][d - 1];
                        *pixel += self.models[c].project(&(truth + displacement)).unwrap()
                            - self.models[c].project(&truth).unwrap();
                    }
                    let size = self.models[c].intrinsics.size;
                    if frame.pixels[d].is_some_and(|p| {
                        p.x < 0.0
                            || p.y < 0.0
                            || p.x >= f64::from(size.width)
                            || p.y >= f64::from(size.height)
                    }) {
                        frame.pixels[d] = None;
                    }
                }
            }
        }
        self
    }

    fn collect(&self, vr: bool, only_head: bool, known: bool) -> VrAnchoredCalibration {
        let mut cal = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
        for (c, model) in self.models.iter().enumerate() {
            let size = model.intrinsics.size;
            cal.add_camera(
                key(c),
                size.width,
                size.height,
                known.then_some(model.intrinsics),
            )
            .unwrap();
        }
        if vr {
            let vr_hz = if matches!(self.motion, Motion::Periodic) {
                200.0
            } else {
                50.0
            };
            for n in 0..=((DURATION + 2.0) * vr_hz) as usize {
                let t = n as f64 / vr_hz;
                for (d, device) in DEVICES.iter().enumerate() {
                    if only_head && d != 0 {
                        continue;
                    }
                    cal.push_vr(&VrPoseSample {
                        device: *device,
                        pose: device_pose(t, d, self.motion),
                        received_at: HostTime::from_secs_f64(t),
                    })
                    .unwrap();
                }
            }
        }
        for (c, stream) in self.frames.iter().enumerate() {
            for frame in stream {
                let mut points = Vec::new();
                if let Some(p) = frame.pixels[0] {
                    points.push((Joint::LeftEar, p.x - 8.0, p.y, 0.95));
                    points.push((Joint::RightEar, p.x + 8.0, p.y, 0.95));
                }
                if !only_head {
                    for (d, joint) in [(1, Joint::LeftWrist), (2, Joint::RightWrist)] {
                        if let Some(p) = frame.pixels[d] {
                            points.push((joint, p.x, p.y, 0.95));
                        }
                    }
                }
                // Positive lag means VR receive time is later than image time.
                let lag = if matches!(self.motion, Motion::Periodic) {
                    [0.040, 0.060, 0.080][c]
                } else {
                    LAGS[c]
                };
                cal.push_keypoints(key(c), HostTime::from_secs_f64(frame.time - lag), &points)
                    .unwrap();
            }
        }
        cal
    }
}

fn triangulate(models: &[CameraModel], pixels: &[Option<Vector2<f64>>]) -> Option<Point3> {
    let mut a = Mat3::zeros();
    let mut b = Vec3::zeros();
    let mut views = 0;
    for (model, pixel) in models.iter().zip(pixels) {
        if let Some(p) = pixel {
            let ray = model.pixel_ray_world(p.x, p.y);
            let orthogonal = Mat3::identity() - ray * ray.transpose();
            a += orthogonal;
            b += orthogonal * model.extrinsics.center().coords;
            views += 1;
        }
    }
    (views >= 2)
        .then(|| a.lu().solve(&b))
        .flatten()
        .map(Point3::from)
}

fn summary(errors: &[f64]) -> (f64, f64) {
    assert!(!errors.is_empty());
    let mut ordered = errors.to_vec();
    ordered.sort_by(f64::total_cmp);
    let rms = (ordered.iter().map(|e| e * e).sum::<f64>() / ordered.len() as f64).sqrt();
    (
        rms,
        ordered[((ordered.len() - 1) as f64 * 0.95).ceil() as usize],
    )
}

fn independent_3d(fixture: &Fixture, report: &VrAnchoredReport) -> ((f64, f64), (f64, f64)) {
    let fitted: Vec<_> = report.cameras.iter().map(|c| c.model).collect();
    let mut errors = Vec::new();
    let mut ideal_board_errors = Vec::new();
    for n in (28.0 * CAMERA_HZ) as usize..fixture.frames[0].len() {
        for d in 0..3 {
            let pixels: Vec<_> = fixture
                .frames
                .iter()
                .map(|stream| stream[n].pixels[d])
                .collect();
            let truth = target(fixture.frames[0][n].time, d, fixture.motion);
            // Exactly the same detections, including outliers and swaps, for
            // the fitted calibration and ideal, perfectly measured board.
            if let (Some(actual), Some(baseline)) = (
                triangulate(&fitted, &pixels),
                triangulate(&fixture.models, &pixels),
            ) {
                errors.push((actual - truth).norm());
                ideal_board_errors.push((baseline - truth).norm());
            }
        }
    }
    (summary(&errors), summary(&ideal_board_errors))
}

fn assert_recovery(fixture: &Fixture, report: &VrAnchoredReport) {
    for (camera, residuals) in &report.leave_one_out {
        eprintln!("synthetic excluded view {}: {residuals:?}", camera.index);
    }
    eprintln!(
        "synthetic acceptance={}, conditioning={:.6}, failed={:?}",
        report.passed, report.conditioning_ratio, report.failed_gates
    );
    assert_eq!(report.cameras.len(), 3);
    assert!(
        report.passed,
        "rejected synthetic fixture: {:?}",
        report.failed_gates
    );
    assert_eq!(
        report.confidence,
        CalibrationConfidence::IndependentMultiCamera
    );
    assert_eq!(report.leave_one_out.len(), 3);
    for (c, result) in report.cameras.iter().enumerate() {
        let expected = fixture.models[c];
        let scale = f64::from(expected.intrinsics.size.height) / 720.0;
        let focal_relative = (result.model.intrinsics.fx / expected.intrinsics.fx - 1.0).abs();
        let pp = Vector2::new(
            result.model.intrinsics.cx - expected.intrinsics.cx,
            result.model.intrinsics.cy - expected.intrinsics.cy,
        )
        .norm()
            / scale;
        let position_error =
            (result.model.extrinsics.center() - expected.extrinsics.center()).norm();
        let angle_error = result
            .model
            .extrinsics
            .rotation
            .angle_to(&expected.extrinsics.rotation);
        let lag_error = (result.lag_s - LAGS[c]).abs();
        let distortion_error =
            (result.model.intrinsics.distortion.k1 - expected.intrinsics.distortion.k1).abs();
        assert!(
            focal_relative < 0.035,
            "focal relative error={focal_relative:.6}"
        );
        assert!(pp < 22.0, "principal point error at 720p={pp:.3}");
        assert!(
            distortion_error < 0.04,
            "radial k1 error={distortion_error:.6}"
        );
        assert!(
            position_error < 0.09,
            "camera translation error m={position_error:.5}"
        );
        assert!(
            angle_error < 0.035,
            "camera rotation error rad={angle_error:.5}"
        );
        assert!(lag_error < 0.012, "lag error s={lag_error:.6}");
        assert!(result.training_progress.occupied_cells >= 8);
        assert!(result.training_progress.hull_fraction >= 0.18);
        assert!(result.training_progress.principal_std_m >= 0.1);
        assert!(result.training_progress.depth_ratio.unwrap() > 1.3);
        assert!(result.holdout.samples.iter().all(|n| *n >= 40));
        assert!(result.holdout.outliers.iter().sum::<usize>() > 0);
        // The documented later 30% time block has a 282ms guard. Count every
        // detection in it, including intentionally corrupted detections.
        let first = fixture
            .frames
            .iter()
            .enumerate()
            .flat_map(|(c, frames)| frames.iter().map(move |f| f.time - LAGS[c]))
            .fold(f64::INFINITY, f64::min);
        let last = fixture
            .frames
            .iter()
            .enumerate()
            .flat_map(|(c, frames)| frames.iter().map(move |f| f.time - LAGS[c]))
            .fold(f64::NEG_INFINITY, f64::max);
        let holdout_start = first + 0.7 * (last - first) + 0.282;
        let expected_holdout = std::array::from_fn(|d| {
            fixture.frames[c]
                .iter()
                .filter(|f| f.time - LAGS[c] > holdout_start && f.pixels[d].is_some())
                .count()
        });
        assert_eq!(
            result.holdout.samples, expected_holdout,
            "holdout observations must not be trimmed"
        );
        eprintln!(
            "synthetic camera {c}: focal_error={:.3}%, pp_error_720p={pp:.3}px, pose_translation={position_error:.4}m, pose_rotation={:.3}deg, lag_error={:.3}ms, train_median={:.3}px, holdout_p95={:.3}px, holdout_rms={:.3}px",
            focal_relative * 100.0,
            angle_error.to_degrees(),
            lag_error * 1000.0,
            result.training.median_px,
            result.holdout.p95_px,
            result.holdout.rms_px
        );
    }
    for (d, (actual, expected)) in report.offsets_m.iter().zip(offsets()).enumerate() {
        let error = (actual - expected).norm();
        eprintln!("synthetic device {d}: local_offset_error={error:.6}m");
        assert!(error < 0.035, "device-local offset recovery failed");
    }
    let cross = report.cross_camera.as_ref().unwrap();
    assert!(cross.rms_m <= 0.08 && cross.p95_m <= 0.12);
    let (fitted, board) = independent_3d(fixture, report);
    eprintln!(
        "synthetic untrimmed holdout triangulation: fitted RMS={:.4}m p95={:.4}m; ideal board same-noise RMS={:.4}m p95={:.4}m; internal cross RMS={:.4}m p95={:.4}m; separate_ears={}",
        fitted.0, fitted.1, board.0, board.1, cross.rms_m, cross.p95_m, fixture.separate_ears
    );
    assert!(fitted.0 <= 0.15 && fitted.1 <= 0.12);
    assert!(fitted.0 <= board.0 + 0.04 && fitted.1 <= board.1 + 0.04);
}

#[test]
#[ignore = "full three-camera accuracy and contamination experiment"]
fn model_exact_midpoint_recovers_unknown_intrinsics_offsets_and_camera_lags() {
    let fixture = Fixture::new(3, 2.0, Motion::Rich, false, true);
    let report = fixture.collect(true, false, false).solve().unwrap();
    assert_recovery(&fixture, &report);
}

#[test]
fn compact_unknown_camera_recovers_focal_and_reports_limited_confidence() {
    let fixture = Fixture::new(1, 2.0, Motion::Rich, false, false).compact();
    let report = fixture.collect(true, false, false).solve().unwrap();
    assert!(report.passed, "{:?}", report.failed_gates);
    assert_eq!(
        report.confidence,
        CalibrationConfidence::SingleCameraUnverified
    );
    let result = &report.cameras[0];
    assert!((result.model.intrinsics.fx / fixture.models[0].intrinsics.fx - 1.0).abs() < 0.035);
    assert!(result.focal_std_px.is_finite() && result.focal_std_px > 0.0);
    assert!(report.cross_camera.is_none() && report.leave_one_out.is_empty());
}

#[test]
#[ignore = "wide-angle fixed-vs-estimated intrinsics, two complete solves"]
fn known_wide_angle_intrinsics_improve_pose_accuracy() {
    let mut model = camera(0);
    model.intrinsics.fx = 630.0;
    model.intrinsics.fy = 630.0;
    model.intrinsics.distortion = Distortion {
        k1: -0.24,
        k2: 0.08,
        p1: 0.003,
        p2: -0.002,
        k3: 0.0,
    };
    let fixture = Fixture::with_models(vec![model], 4.0, Motion::Rich, true, true);
    let unknown = fixture.collect(true, false, false).solve().unwrap();
    let known = fixture.collect(true, false, true).solve().unwrap();
    assert_eq!(known.cameras.len(), 1);
    assert_eq!(unknown.cameras.len(), 1);
    assert_eq!(known.cameras[0].model.intrinsics, model.intrinsics);
    assert_eq!(known.cameras[0].focal_std_px, 0.0);
    assert_eq!(known.cameras[0].principal_std_px, [0.0; 2]);
    assert!(!has(&known, VrAnchoredGate::FocalUncertainty));
    let pose_error = |r: &VrAnchoredReport| {
        (r.cameras[0].model.extrinsics.center() - model.extrinsics.center()).norm()
    };
    eprintln!(
        "synthetic wide-angle known: passed={} gates={:?} position_mm={:.3} rotation_deg={:.3} holdout_p95={:.3}; unknown: passed={} gates={:?} position_mm={:.3} rotation_deg={:.3} holdout_p95={:.3}",
        known.passed,
        known.failed_gates,
        pose_error(&known) * 1000.0,
        known.cameras[0]
            .model
            .extrinsics
            .rotation
            .angle_to(&model.extrinsics.rotation)
            .to_degrees(),
        known.cameras[0].holdout.p95_px,
        unknown.passed,
        unknown.failed_gates,
        pose_error(&unknown) * 1000.0,
        unknown.cameras[0]
            .model
            .extrinsics
            .rotation
            .angle_to(&model.extrinsics.rotation)
            .to_degrees(),
        unknown.cameras[0].holdout.p95_px
    );
    assert!(known.passed, "{:?}", known.failed_gates);
    assert!(pose_error(&known) <= pose_error(&unknown));
}

#[test]
#[ignore = "non-rigid wrist model mismatch with 4-6 px detector noise, three cameras"]
fn non_rigid_wrists_and_realistic_image_noise_report_default_gate_behavior() {
    for sigma in [4.0, 6.0] {
        let fixture = Fixture::new(3, sigma, Motion::Rich, true, true).wrist_jitter();
        let report = fixture.collect(true, false, false).solve().unwrap();
        assert_eq!(report.cameras.len(), 3);
        let cross = report.cross_camera.as_ref().unwrap();
        let (fitted, _) = independent_3d(&fixture, &report);
        eprintln!(
            "synthetic wrist +/-15mm sigma={sigma}: passed={}, gates={:?}, holdout_p95={:?}, cross_rms_mm={:.3} cross_p95_mm={:.3}, truth_rms_mm={:.3} truth_p95_mm={:.3}",
            report.passed,
            report.failed_gates,
            report
                .cameras
                .iter()
                .map(|c| c.holdout.p95_px)
                .collect::<Vec<_>>(),
            cross.rms_m * 1000.0,
            cross.p95_m * 1000.0,
            fitted.0 * 1000.0,
            fitted.1 * 1000.0
        );
        assert_eq!(report.passed, report.failed_gates.is_empty());
        assert_eq!(
            report.passed,
            sigma == 4.0,
            "fixed-seed model-mismatch regression: {:?}",
            report.failed_gates
        );
        if report.passed {
            assert!(cross.rms_m <= 0.08 && cross.p95_m <= 0.12);
        } else {
            assert!(
                has(&report, VrAnchoredGate::HoldoutResidual)
                    || has(&report, VrAnchoredGate::LeaveOneCameraOut)
                    || has(&report, VrAnchoredGate::CrossCamera3d)
            );
        }
    }
}

#[test]
#[ignore = "longer synthetic detector-noise and perspective-midpoint sensitivity experiment"]
fn separate_projected_ears_and_two_to_six_pixel_noise_sweep() {
    for separate_ears in [false, true] {
        for sigma in [2.0, 4.0, 6.0] {
            let fixture = Fixture::new(3, sigma, Motion::Rich, separate_ears, true);
            let report = fixture.collect(true, false, false).solve().unwrap();
            let (fitted, board) = independent_3d(&fixture, &report);
            eprintln!(
                "synthetic sensitivity sigma={sigma}px, separately_projected_ears={separate_ears}: accepted={}, failed={:?}, RMS={:.4}m p95={:.4}m, ideal_board_RMS={:.4}m ideal_board_p95={:.4}m",
                report.passed, report.failed_gates, fitted.0, fitted.1, board.0, board.1
            );
            // Increased detector noise may correctly fail pixel-quality gates.
            // Acceptance must never bypass the independent metric gates.
            if report.passed {
                assert!(fitted.0 <= 0.15 && fitted.1 <= 0.12);
            }
            if sigma == 2.0 {
                assert_recovery(&fixture, &report);
            }
        }
    }
}

fn has(report: &VrAnchoredReport, gate: VrAnchoredGate) -> bool {
    report.failed_gates.iter().any(|f| f.gate == gate)
}

#[test]
fn missing_vr_and_one_device_cannot_be_accepted() {
    let fixture = Fixture::new(2, 0.0, Motion::Rich, false, false);
    let no_vr = fixture.collect(false, false, false);
    assert!(
        no_vr
            .progress()
            .iter()
            .all(|p| p.hint == VrAnchoredHint::NeedVr)
    );
    let report = no_vr.solve().unwrap();
    assert!(!report.passed && has(&report, VrAnchoredGate::NeedVr));
    let one = fixture.collect(true, true, false).solve().unwrap();
    assert!(!one.passed && has(&one, VrAnchoredGate::Samples));
}

#[test]
fn centre_planar_unrotated_and_constant_velocity_motion_are_flagged() {
    for (motion, gates) in [
        (Motion::Centre, &[VrAnchoredGate::ImageCoverage][..]),
        (Motion::Planar, &[VrAnchoredGate::PlanarMotion][..]),
        (Motion::SingleDepth, &[VrAnchoredGate::PlanarMotion][..]),
        (
            Motion::FixedWrists,
            &[
                VrAnchoredGate::LeftWristRotation,
                VrAnchoredGate::RightWristRotation,
            ][..],
        ),
        (
            Motion::ConstantVelocity,
            &[VrAnchoredGate::PlanarMotion, VrAnchoredGate::HeadRotation][..],
        ),
    ] {
        let fixture = Fixture::new(2, 0.0, motion, false, false);
        let known = !matches!(motion, Motion::Centre);
        let report = fixture.collect(true, false, known).solve().unwrap();
        assert!(!report.passed);
        for gate in gates {
            assert!(
                has(&report, *gate),
                "missing expected gate {gate:?}; actual={:?}",
                report.failed_gates
            );
        }
    }
}

#[test]
fn one_camera_is_explicitly_without_independent_validation() {
    let fixture = Fixture::new(1, 2.0, Motion::Rich, false, true).compact();
    let report = fixture.collect(true, false, true).solve().unwrap();
    assert_eq!(
        report.confidence,
        CalibrationConfidence::SingleCameraUnverified
    );
    assert!(report.cross_camera.is_none());
    assert!(report.leave_one_out.is_empty());
    assert_eq!(report.cameras.len(), 1);
    assert_eq!(
        report.cameras[0].model.intrinsics,
        fixture.models[0].intrinsics
    );
}

#[test]
#[ignore = "longer constant-screw lag/camera ambiguity with rich independent device rotations"]
fn constant_twist_is_time_unobservable_despite_rotational_diversity() {
    let fixture = Fixture::new(3, 0.5, Motion::ConstantTwist, false, false);
    let collector = fixture.collect(true, false, true);
    assert!(
        collector
            .progress()
            .iter()
            .all(|p| p.rotation_diversity.iter().all(|r| *r > 0.12) && p.principal_std_m > 0.1)
    );
    let report = collector.solve().unwrap();
    eprintln!(
        "synthetic constant-screw ambiguity: accepted={}, fitted_cameras={}, failed={:?}",
        report.passed,
        report.cameras.len(),
        report.failed_gates
    );
    assert_eq!(
        report.cameras.len(),
        3,
        "ambiguity test must reach numerical fitting"
    );
    assert!(!report.passed && has(&report, VrAnchoredGate::TimeUnobservable));
}

#[test]
#[ignore = "full-range lag profiling regression for distant 160ms periodic aliases"]
fn periodic_rich_motion_rejects_distant_lag_aliases_despite_local_observability() {
    let fixture = Fixture::new(3, 0.2, Motion::Periodic, false, false);
    let collector = fixture.collect(true, false, true);
    for p in collector.progress() {
        assert!(p.rotation_diversity.iter().all(|r| *r > 0.12));
        assert!(p.principal_std_m > 0.1);
        assert!(p.occupied_cells >= 8 && p.hull_fraction > 0.18);
    }
    // A 160ms shift maps 32 exact VR interpolation intervals onto themselves.
    // Thus it is an alias even between sample knots, beyond the former local
    // +/-40ms and +/-80ms ambiguity checks. All true offsets remain nonzero.
    for t in [1.0123, 7.089, 25.137] {
        for d in 0..3 {
            let a = device_pose(t, d, Motion::Periodic);
            let b = device_pose(t + 0.160, d, Motion::Periodic);
            assert!((a.position - b.position).norm() < 1e-10);
            assert!(a.rotation.angle_to(&b.rotation) < 1e-10);
        }
    }
    let report = collector.solve().unwrap();
    eprintln!(
        "synthetic 160ms periodic aliases: accepted={}, fitted_cameras={}, conditioning={:.6}, local_lag_std_ms={:?}, failed={:?}",
        report.passed,
        report.cameras.len(),
        report.conditioning_ratio,
        report
            .cameras
            .iter()
            .map(|c| c.lag_std_s * 1000.0)
            .collect::<Vec<_>>(),
        report.failed_gates
    );
    assert_eq!(
        report.cameras.len(),
        3,
        "periodic fixture must reach numerical fitting"
    );
    assert!(report.conditioning_ratio > 0.002);
    assert!(report.cameras.iter().all(|c| c.lag_std_s < 0.015));
    assert!(!report.passed && has(&report, VrAnchoredGate::TimeUnobservable));
}

#[test]
#[ignore = "two complete solves to verify untouched holdout cannot train the calibration"]
fn holdout_only_corruption_does_not_change_fitted_parameters() {
    let fixture = Fixture::new(3, 2.0, Motion::Rich, false, true);
    let mut corrupted = fixture.clone();
    for (c, frames) in corrupted.frames.iter_mut().enumerate() {
        let size = corrupted.models[c].intrinsics.size;
        for frame in frames.iter_mut().filter(|f| f.time > 28.0 && f.time < 36.9) {
            if frame.time > 35.0 {
                frame.pixels = [None; 3];
                continue;
            }
            for p in frame.pixels.iter_mut().flatten() {
                p.x = (p.x + 40.0).clamp(9.1, f64::from(size.width) - 9.1);
                p.y = (p.y - 20.0).clamp(2.1, f64::from(size.height) - 2.1);
            }
        }
    }
    let original = fixture.collect(true, false, false).solve().unwrap();
    let altered = corrupted.collect(true, false, false).solve().unwrap();
    assert!(original.passed);
    assert_eq!(original.offsets_m, altered.offsets_m);
    assert_eq!(original.cameras.len(), altered.cameras.len());
    for (a, b) in original.cameras.iter().zip(&altered.cameras) {
        assert_eq!(a.model, b.model);
        assert_eq!(a.lag_s, b.lag_s);
        assert_eq!(a.training, b.training);
        assert!(
            a.holdout
                .samples
                .iter()
                .zip(b.holdout.samples)
                .all(|(a, b)| *a > b)
        );
        assert!(b.holdout.rms_px > a.holdout.rms_px + 10.0);
    }
    assert!(!altered.passed && has(&altered, VrAnchoredGate::HoldoutResidual));
}

#[test]
fn collector_validates_scores_ears_timestamps_and_limits() {
    let mut cal = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
    cal.add_camera(key(0), 1280, 720, None).unwrap();
    assert_eq!(
        cal.add_camera(key(0), 1280, 720, None),
        Err(VrAnchoredError::Camera)
    );
    assert_eq!(
        cal.add_camera(key(1), 0, 720, None),
        Err(VrAnchoredError::InvalidSample)
    );
    for score in [f32::NAN, -0.01, 1.01] {
        assert_eq!(
            cal.push_keypoints(
                key(0),
                HostTime(0),
                &[(Joint::LeftEar, 400.0, 300.0, score)]
            ),
            Err(VrAnchoredError::InvalidSample)
        );
    }
    let ear = (Joint::LeftEar, 400.0, 300.0, 0.9);
    assert_eq!(
        cal.push_keypoints(key(0), HostTime(0), &[ear, ear]),
        Err(VrAnchoredError::InvalidSample)
    );
    assert_eq!(
        cal.push_keypoints(
            key(0),
            HostTime(0),
            &[(Joint::LeftWrist, 1280.0, 300.0, 0.9)]
        ),
        Err(VrAnchoredError::InvalidSample)
    );
    for n in 0..101 {
        for device in DEVICES {
            cal.push_vr(&VrPoseSample {
                device,
                pose: Pose3::identity(),
                received_at: HostTime::from_secs_f64(n as f64 * 0.02),
            })
            .unwrap();
        }
    }
    for position in [Vec3::new(f64::NAN, 0.0, 0.0), Vec3::new(101.0, 0.0, 0.0)] {
        assert_eq!(
            cal.push_vr(&VrPoseSample {
                device: VrDevice::Head,
                pose: Pose3 {
                    position,
                    rotation: Quat::identity()
                },
                received_at: HostTime::from_secs_f64(2.01)
            }),
            Err(VrAnchoredError::InvalidSample)
        );
    }
    let valid = VrPoseSample {
        device: VrDevice::Head,
        pose: Pose3::identity(),
        received_at: HostTime::from_secs_f64(2.01),
    };
    cal.push_vr(&valid).unwrap();
    assert_eq!(cal.push_vr(&valid), Err(VrAnchoredError::NonMonotonicTime));
    cal.push_keypoints(key(0), HostTime::from_secs_f64(0.5), &[ear])
        .unwrap();
    assert_eq!(cal.progress()[0].samples, [0, 0, 0]);
    let low = (Joint::RightEar, 416.0, 300.0, 0.49);
    cal.push_keypoints(key(0), HostTime::from_secs_f64(0.6), &[ear, low])
        .unwrap();
    assert_eq!(cal.progress()[0].samples, [0, 0, 0]);
    cal.push_keypoints(
        key(0),
        HostTime::from_secs_f64(0.7),
        &[
            ear,
            (Joint::RightEar, 416.0, 300.0, 0.5),
            (Joint::LeftWrist, 500.0, 300.0, 0.5),
        ],
    )
    .unwrap();
    assert_eq!(cal.progress()[0].samples, [1, 1, 0]);
    assert_eq!(
        cal.push_keypoints(key(0), HostTime::from_secs_f64(0.7), &[]),
        Err(VrAnchoredError::NonMonotonicTime)
    );
    assert_eq!(
        cal.push_keypoints(key(0), HostTime::from_secs_f64(121.0), &[]),
        Err(VrAnchoredError::Capacity)
    );
    assert_eq!(
        cal.push_keypoints(key(9), HostTime(0), &[]),
        Err(VrAnchoredError::Camera)
    );
    let invalid = VrAnchoredConfig {
        min_duration_s: f64::NAN,
        ..VrAnchoredConfig::default()
    };
    assert!(matches!(
        VrAnchoredCalibration::new(invalid),
        Err(VrAnchoredError::InvalidConfig)
    ));
    for index in 1..4 {
        cal.add_camera(key(index), 1280, 720, None).unwrap();
    }
    assert_eq!(
        cal.add_camera(key(4), 1280, 720, None),
        Err(VrAnchoredError::Capacity)
    );
    let mut bounded = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
    bounded.add_camera(key(0), 1280, 720, None).unwrap();
    for n in 0..3000 {
        bounded
            .push_keypoints(key(0), HostTime::from_secs_f64(n as f64 * 0.01), &[])
            .unwrap();
    }
    assert_eq!(
        bounded.push_keypoints(key(0), HostTime::from_secs_f64(30.0), &[]),
        Err(VrAnchoredError::Capacity)
    );
}

#[test]
#[ignore = "release collection/progress benchmark: four 60 Hz cameras, three 90 Hz VR devices, 120 s"]
fn collection_cap_progress_benchmark() {
    use std::{hint::black_box, time::Instant};

    let mut solver = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
    for c in 0..4 {
        solver.add_camera(key(c), 1280, 720, None).unwrap();
    }
    let vr: Vec<_> = (0..10800)
        .flat_map(|n| {
            DEVICES.into_iter().enumerate().map(move |(d, device)| {
                let time = n as f64 / 90.0;
                VrPoseSample {
                    device,
                    pose: device_pose(time, d, Motion::Rich),
                    received_at: HostTime::from_secs_f64(time),
                }
            })
        })
        .collect();
    let start = Instant::now();
    for v in &vr {
        solver.push_vr(black_box(v)).unwrap();
    }
    let vr_elapsed = start.elapsed();
    let points = [
        (Joint::LeftEar, 490.0, 300.0, 0.9),
        (Joint::RightEar, 510.0, 300.0, 0.9),
        (Joint::LeftWrist, 200.0, 500.0, 0.9),
        (Joint::RightWrist, 1000.0, 200.0, 0.9),
    ];
    let mut accepted = 0;
    let mut capacity = 0;
    let mut accepted_elapsed = std::time::Duration::ZERO;
    let start = Instant::now();
    for n in 0..7200 {
        if n == 3000 {
            accepted_elapsed = start.elapsed();
        }
        for c in 0..4 {
            match solver.push_keypoints(key(c), HostTime::from_secs_f64(n as f64 / 60.0), &points) {
                Ok(()) => accepted += 1,
                Err(VrAnchoredError::Capacity) => capacity += 1,
                other => panic!("unexpected collection result: {other:?}"),
            }
        }
    }
    let frames_elapsed = start.elapsed();
    let mut times = Vec::new();
    for _ in 0..20 {
        let start = Instant::now();
        black_box(solver.progress());
        times.push(start.elapsed().as_secs_f64() * 1000.0);
    }
    times.sort_by(f64::total_cmp);
    eprintln!(
        "synthetic collection cap: vr={} push_vr_total_ms={:.3} push_vr_mean_us={:.3}; frames_accepted={accepted} frames_capacity_rejected={capacity} push_keypoints_total_ms={:.3} mean_attempt_us={:.3} accepted_mean_us={:.3}; progress_ms min={:.3} median={:.3} max={:.3}",
        vr.len(),
        vr_elapsed.as_secs_f64() * 1000.0,
        vr_elapsed.as_secs_f64() * 1e6 / vr.len() as f64,
        frames_elapsed.as_secs_f64() * 1000.0,
        frames_elapsed.as_secs_f64() * 1e6 / 28800.0,
        accepted_elapsed.as_secs_f64() * 1e6 / accepted as f64,
        times[0],
        times[10],
        times[19]
    );
    assert_eq!(accepted, 12000);
    assert_eq!(capacity, 16800);
}

#[test]
#[ignore = "before/after solve report bit fingerprint; emits no coordinates"]
fn solve_report_bit_fingerprint() {
    for known in [false, true] {
        let fixture = Fixture::new(1, 2.0, Motion::Rich, false, false).compact();
        let solver = fixture.collect(true, false, known);
        // Collection progress must not affect any fitting or validation value.
        for _ in 0..4 {
            solver.progress();
        }
        let report = solver.solve().unwrap();
        assert!(report.passed);
        let bytes = serde_json::to_vec(&report).unwrap();
        let hash = bytes.iter().fold(0xcbf29ce484222325u64, |hash, byte| {
            (hash ^ u64::from(*byte)).wrapping_mul(0x100000001b3)
        });
        eprintln!(
            "synthetic solve report known={known}: bytes={} fingerprint={hash:016x}",
            bytes.len()
        );
    }
}

#[test]
#[ignore = "release 120 s input timeline with incremental progress every 250 ms"]
fn collection_stream_progress_benchmark() {
    use std::{hint::black_box, time::Instant};

    let mut solver = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
    for c in 0..4 {
        solver.add_camera(key(c), 1280, 720, None).unwrap();
    }
    let mut active_ms = Vec::new();
    let mut capped_ms = Vec::new();
    let mut accepted = 0;
    let mut capacity = 0;
    for tick in 0..21600 {
        let time = tick as f64 / 180.0;
        if tick % 2 == 0 {
            for (d, device) in DEVICES.into_iter().enumerate() {
                solver
                    .push_vr(&VrPoseSample {
                        device,
                        received_at: HostTime::from_secs_f64(time),
                        pose: device_pose(time, d, Motion::Rich),
                    })
                    .unwrap();
            }
        }
        if tick % 3 == 0 {
            let u = 600.0 + 500.0 * time.sin();
            let v = 350.0 + 300.0 * (time * 1.7).cos();
            let points = [
                (Joint::LeftEar, u - 5.0, v, 0.9),
                (Joint::RightEar, u + 5.0, v, 0.9),
                (Joint::LeftWrist, 1200.0 - u, v, 0.9),
                (Joint::RightWrist, u, 700.0 - v, 0.9),
            ];
            for c in 0..4 {
                match solver.push_keypoints(key(c), HostTime::from_secs_f64(time), &points) {
                    Ok(()) => accepted += 1,
                    Err(VrAnchoredError::Capacity) => capacity += 1,
                    other => panic!("unexpected collection result: {other:?}"),
                }
            }
        }
        if tick % 45 == 44 {
            let start = Instant::now();
            black_box(solver.progress());
            let elapsed_ms = start.elapsed().as_secs_f64() * 1000.0;
            if tick < 9000 {
                active_ms.push(elapsed_ms);
            } else {
                capped_ms.push(elapsed_ms);
            }
        }
    }
    active_ms.sort_by(f64::total_cmp);
    capped_ms.sort_by(f64::total_cmp);
    eprintln!(
        "synthetic streamed progress_ms: active median={:.3} max={:.3}; at_frame_cap median={:.3} max={:.3}; frames_accepted={accepted} frames_capacity_rejected={capacity}",
        active_ms[active_ms.len() / 2],
        active_ms.last().unwrap(),
        capped_ms[capped_ms.len() / 2],
        capped_ms.last().unwrap()
    );
    assert_eq!(accepted, 12000);
    assert_eq!(capacity, 16800);
    for progress in solver.progress() {
        assert_eq!(progress.samples, [2987; 3]);
    }
}
