//! Deterministic full-body fixture, independent of the solver geometry.
//! Height means crown-to-floor; upright ears are at 0.936 * height.
//! Proportions are synthetic assumptions, not measured anatomical constants.

use mocap_calibration::body_anchored::{
    BodyAnchoredCalibration, BodyAnchoredConfig, BodyAnchoredReport,
};
use mocap_core::{
    CameraKey, CameraModel, DeviceId, Distortion, Extrinsics, HostTime, ImageSize, Intrinsics,
    Joint, Mat3, Point3, Quat, Vec3,
};
use nalgebra::Vector2;

pub const HEIGHT: f64 = 1.74;
pub const HZ: f64 = 20.0;
pub const LAGS: [f64; 4] = [0.0, 0.040, -0.035, 0.020];

pub fn key(index: usize) -> CameraKey {
    CameraKey {
        device: DeviceId::LOCAL,
        index: index as u32,
    }
}

fn root(t: f64) -> Vec3 {
    let elapsed = (t - 3.0).max(0.0);
    // Start walking from rest, with a one-second acceleration time constant.
    let t = elapsed - (1.0 - (-elapsed * 0.9).exp()) / 0.9;
    Vec3::new(
        0.95 * (0.47 * t).sin(),
        0.0,
        0.65 * ((0.47 * t).cos() - 1.0),
    )
}

fn yaw(t: f64) -> Quat {
    Quat::from_axis_angle(&Vec3::y_axis(), 0.35 * (0.43 * (t - 3.0).max(0.0)).sin())
}

/// Alternating 60%-stance walking. Stance feet are fixed in world coordinates;
/// two-link leg IK and arm FK preserve symmetric thigh/shin/upper/forearm lengths.
pub fn body(t: f64) -> [Point3; 25] {
    let h = HEIGHT;
    let rotation = yaw(t);
    // Upright standing provides explicit height evidence. Walking lowers the
    // pelvis; those bent-knee frames must not determine metric scale.
    let pelvis_y = if t < 3.0 {
        0.545
    } else {
        0.522 + 0.002 * (t * 8.0).cos()
    };
    let pelvis = root(t) + Vec3::new(0.0, pelvis_y * h, 0.0);
    let mut points = [Point3::origin(); 25];
    for side in [-1.0_f64, 1.0] {
        let joints = if side < 0.0 {
            [
                Joint::LeftHip,
                Joint::LeftKnee,
                Joint::LeftAnkle,
                Joint::LeftShoulder,
                Joint::LeftElbow,
                Joint::LeftWrist,
                Joint::LeftEar,
                Joint::LeftEye,
                Joint::LeftHeel,
                Joint::LeftBigToe,
                Joint::LeftSmallToe,
                Joint::LeftFootTip,
            ]
        } else {
            [
                Joint::RightHip,
                Joint::RightKnee,
                Joint::RightAnkle,
                Joint::RightShoulder,
                Joint::RightElbow,
                Joint::RightWrist,
                Joint::RightEar,
                Joint::RightEye,
                Joint::RightHeel,
                Joint::RightBigToe,
                Joint::RightSmallToe,
                Joint::RightFootTip,
            ]
        };
        let hip = pelvis + rotation * Vec3::new(side * 0.075 * h, 0.0, 0.0);
        let shoulder = pelvis + rotation * Vec3::new(side * 0.115 * h, 0.29 * h, 0.0);
        let cycle_s = 1.45;
        let offset = if side < 0.0 { 0.0 } else { cycle_s * 0.5 };
        let start = ((t + offset) / cycle_s).floor() * cycle_s - offset;
        let phase = (t - start) / cycle_s;
        let anchor = |time: f64| {
            if time < 3.0 {
                return Vec3::new(side * 0.10 * h, 0.040 * h, 0.0);
            }
            let time = time + 0.3 * cycle_s;
            root(time) + yaw(time) * Vec3::new(side * 0.10 * h, 0.040 * h, 0.0)
        };
        let (ankle, foot_rotation) = if t < 3.0 {
            (Vec3::new(side * 0.10 * h, 0.040 * h, 0.0), Quat::identity())
        } else if phase < 0.6 {
            (anchor(start), yaw(start))
        } else {
            let f = (phase - 0.6) / 0.4;
            let smooth = f * f * (3.0 - 2.0 * f);
            (
                anchor(start).lerp(&anchor(start + cycle_s), smooth)
                    + Vec3::y() * (std::f64::consts::PI * f).sin() * 0.08 * h,
                yaw(start).slerp(&yaw(start + cycle_s), smooth),
            )
        };
        let link = 0.255 * h;
        let delta = ankle - hip;
        let direction = delta.normalize();
        let forward = rotation * -Vec3::z();
        let bend = (forward - direction * forward.dot(&direction)).normalize();
        assert!(delta.norm() < 2.0 * link, "fixture leg unreachable at {t}");
        let knee = (hip + ankle) * 0.5 + bend * (link * link - delta.norm_squared() * 0.25).sqrt();
        let swing = side * 0.85 * (4.1 * t).sin() + 0.35 * (0.61 * t).sin();
        let upper = Vec3::new(
            side * (0.20 + 0.20 * (0.73 * t).sin()),
            -swing.cos(),
            swing.sin(),
        )
        .normalize()
            * (0.186 * h);
        let lower = Vec3::new(side * 0.25, -(swing + 0.65).cos(), (swing + 0.65).sin()).normalize()
            * (0.146 * h);
        let elbow = shoulder + rotation * upper;
        let wrist = elbow + rotation * lower;
        let ear = pelvis + rotation * Vec3::new(side * 0.047 * h, 0.391 * h, 0.0);
        let eye = pelvis + rotation * Vec3::new(side * 0.023 * h, 0.416 * h, -0.045 * h);
        for (joint, position) in joints[..8]
            .iter()
            .zip([hip, knee, ankle, shoulder, elbow, wrist, ear, eye])
        {
            points[joint.index()] = Point3::from(position);
        }
        for (joint, foot_offset) in joints[8..].iter().zip([
            Vec3::new(0.0, -0.040 * h, 0.035 * h),
            Vec3::new(-side * 0.018 * h, -0.040 * h, -0.095 * h),
            Vec3::new(side * 0.022 * h, -0.040 * h, -0.085 * h),
            Vec3::new(0.0, -0.040 * h, -0.100 * h),
        ]) {
            points[joint.index()] = Point3::from(ankle + foot_rotation * foot_offset);
        }
    }
    points[Joint::Nose.index()] =
        Point3::from(pelvis + rotation * Vec3::new(0.0, 0.403 * h, -0.065 * h));
    points
}

pub fn camera(index: usize) -> CameraModel {
    let center = [
        Vec3::new(-2.8, 1.35, -3.1),
        Vec3::new(2.9, 1.60, -2.9),
        Vec3::new(-2.6, 1.20, 2.9),
        Vec3::new(2.8, 1.50, 3.0),
    ][index];
    let forward = (Vec3::new(0.0, 0.9, 0.0) - center).normalize();
    let right = forward.cross(&Vec3::y()).normalize();
    let down = forward.cross(&right);
    let rotation = Quat::from_matrix(&Mat3::from_rows(&[
        right.transpose(),
        down.transpose(),
        forward.transpose(),
    ]));
    let f = [850.0, 820.0, 900.0, 870.0][index];
    CameraModel {
        intrinsics: Intrinsics {
            size: ImageSize {
                width: 1280,
                height: 960,
            },
            fx: f,
            fy: f,
            cx: 639.5,
            cy: 479.5,
            distortion: Distortion {
                k1: [-0.035, -0.025, -0.045, -0.020][index],
                k2: 0.006,
                ..Distortion::default()
            },
            revision: 1,
        },
        extrinsics: Extrinsics {
            rotation,
            translation: -(rotation * center),
        },
    }
}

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

pub struct Frame {
    pub time: f64,
    pub points: Vec<(Joint, f64, f64, f32)>,
}
pub struct Fixture {
    pub models: Vec<CameraModel>,
    pub streams: Vec<Vec<Frame>>,
    pub duration: f64,
    pub lagged: bool,
}
impl Fixture {
    pub fn new(cameras: usize, duration: f64, sigma_px: f64, corrupt: bool, lagged: bool) -> Self {
        let models: Vec<_> = (0..cameras).map(camera).collect();
        let mut noise = Noise(0x6b65_676c_6f77_2026);
        let streams = models
            .iter()
            .enumerate()
            .map(|(c, model)| {
                (0..=(duration * HZ) as usize)
                    .map(|n| {
                        let time = 1.0 + n as f64 / HZ;
                        let pose = body(time);
                        let swap = corrupt && (n + c * 23) % 127 == 29;
                        let points = Joint::ALL
                            .iter()
                            .filter_map(|joint| {
                                if corrupt && noise.uniform() < 0.08 {
                                    return None;
                                }
                                let mut p = model.project(&pose[joint.index()])?;
                                p += noise.gaussian() * sigma_px;
                                let size = model.intrinsics.size;
                                if p.x < 0.0
                                    || p.y < 0.0
                                    || p.x >= f64::from(size.width)
                                    || p.y >= f64::from(size.height)
                                {
                                    return None;
                                }
                                Some((if swap { joint.mirrored() } else { *joint }, p.x, p.y, 0.95))
                            })
                            .collect();
                        Frame {
                            time: time + if lagged { LAGS[c] } else { 0.0 },
                            points,
                        }
                    })
                    .collect()
            })
            .collect();
        Self {
            models,
            streams,
            duration,
            lagged,
        }
    }
    pub fn calibration(&self, known: bool, height: Option<f64>) -> BodyAnchoredCalibration {
        let mut result =
            BodyAnchoredCalibration::new(BodyAnchoredConfig::default(), height).unwrap();
        for (c, model) in self.models.iter().enumerate() {
            let size = model.intrinsics.size;
            result
                .add_camera(
                    key(c),
                    size.width,
                    size.height,
                    known.then_some(model.intrinsics),
                )
                .unwrap();
        }
        for (c, _) in self.models.iter().enumerate() {
            for frame in &self.streams[c] {
                result
                    .push_keypoints(key(c), HostTime::from_secs_f64(frame.time), &frame.points)
                    .unwrap();
            }
        }
        result
    }
}

/// Ray least squares, independent of solver triangulation.
pub fn triangulate(models: &[CameraModel], pixels: &[Vector2<f64>]) -> Option<Point3> {
    let mut a = Mat3::zeros();
    let mut b = Vec3::zeros();
    for (model, pixel) in models.iter().zip(pixels) {
        let d = model.pixel_ray_world(pixel.x, pixel.y);
        let normal = Mat3::identity() - d * d.transpose();
        a += normal;
        b += normal * model.extrinsics.center().coords;
    }
    Some(Point3::from(a.lu().solve(&b)?))
}

pub struct Similarity {
    pub rotation: Mat3,
    pub scale: f64,
    pub translation: Vec3,
    pub rms: f64,
}

pub struct Measurements {
    pub similarity_rms_m: f64,
    pub noisy_holdout_similarity_rms_m: Option<f64>,
    pub scale_error_fraction: f64,
    pub floor_rms_m: f64,
    pub up_error_deg: f64,
    pub max_focal_error_fraction: f64,
    pub max_baseline_error_fraction: f64,
    pub max_camera_center_error_m: f64,
    pub max_optical_angle_error_deg: f64,
    pub facing_error_deg: f64,
}
/// Proper similarity: determinant correction prevents reflection alignment.
pub fn similarity(from: &[Point3], to: &[Point3]) -> Similarity {
    assert_eq!(from.len(), to.len());
    let mean =
        |points: &[Point3]| points.iter().map(|p| p.coords).sum::<Vec3>() / points.len() as f64;
    let x = mean(from);
    let y = mean(to);
    let mut covariance = Mat3::zeros();
    let mut variance = 0.0;
    for (a, b) in from.iter().zip(to) {
        covariance += (b.coords - y) * (a.coords - x).transpose();
        variance += (a.coords - x).norm_squared();
    }
    let svd = covariance.svd(true, true);
    let u = svd.u.unwrap();
    let v_t = svd.v_t.unwrap();
    let mut correction = Mat3::identity();
    correction[(2, 2)] = (u * v_t).determinant().signum();
    let rotation = u * correction * v_t;
    let scale = svd
        .singular_values
        .component_mul(&correction.diagonal())
        .sum()
        / variance;
    let translation = y - rotation * x * scale;
    let rms = (from
        .iter()
        .zip(to)
        .map(|(a, b)| (rotation * a.coords * scale + translation - b.coords).norm_squared())
        .sum::<f64>()
        / from.len() as f64)
        .sqrt();
    Similarity {
        rotation,
        scale,
        translation,
        rms,
    }
}

fn angle_degrees(a: Vec3, b: Vec3) -> f64 {
    a.normalize()
        .dot(&b.normalize())
        .clamp(-1.0, 1.0)
        .acos()
        .to_degrees()
}

fn observed(stream: &[Frame], time: f64, joint: Joint) -> Option<Vector2<f64>> {
    let pixel = |frame: &Frame| {
        frame
            .points
            .iter()
            .find(|p| p.0 == joint)
            .map(|p| Vector2::new(p.1, p.2))
    };
    let index = stream.partition_point(|frame| frame.time < time);
    if let Some(frame) = stream.get(index)
        && (frame.time - time).abs() < 1e-8
    {
        return pixel(frame);
    }
    if index == 0 || index == stream.len() {
        return None;
    }
    let (a, b) = (&stream[index - 1], &stream[index]);
    let f = (time - a.time) / (b.time - a.time);
    Some(pixel(a)?.lerp(&pixel(b)?, f))
}

/// Evaluate actual noisy held-out image observations, including labelled swaps,
/// missing detections and estimated lag. All available views enter ordinary
/// least squares, without using the solver's latent 3D points or outlier masks.
fn noisy_holdout_rms(fixture: &Fixture, report: &BodyAnchoredReport) -> Option<f64> {
    let mut recovered = Vec::new();
    let mut truth = Vec::new();
    let mut unavailable = 0;
    let mut failed = 0;
    for n in 0..120 {
        let start = 1.0 + fixture.duration * 0.7 + 0.25;
        let end = 1.0 + fixture.duration - 0.25;
        let time = start + n as f64 / 119.0 * (end - start);
        let pose = body(time);
        for joint in Joint::ALL {
            let views: Vec<_> = report
                .cameras
                .iter()
                .filter_map(|camera| {
                    observed(
                        &fixture.streams[camera.camera.index as usize],
                        time + camera.lag_s,
                        joint,
                    )
                    .map(|pixel| (camera.model, pixel))
                })
                .collect();
            if views.len() < 2 {
                unavailable += 1;
                continue;
            }
            let (models, pixels): (Vec<_>, Vec<_>) = views.into_iter().unzip();
            if let Some(p) = triangulate(&models, &pixels).filter(|p| {
                p.coords.iter().all(|x| x.is_finite())
                    && models
                        .iter()
                        .all(|m| m.extrinsics.world_to_camera(p).z > 0.0)
            }) {
                recovered.push(p);
                truth.push(pose[joint.index()]);
            } else {
                failed += 1;
            }
        }
    }
    let rms = (recovered.len() > 3).then(|| similarity(&recovered, &truth).rms);
    println!(
        "  noisy_holdout_all_available_views_least_squares: samples={} unavailable={} failed={} similarity_rms_mm={:?}",
        recovered.len(),
        unavailable,
        failed,
        rms.map(|v| v * 1000.0)
    );
    rms
}

/// Always print rejection and measurements. Camera geometry is measured using
/// clean synchronous pixels to isolate camera fit from detector/timing error.
/// Actual noisy-data residuals are printed separately, directly from the report.
pub fn print_metrics(
    fixture: &Fixture,
    report: &BodyAnchoredReport,
    label: &str,
) -> Option<Measurements> {
    println!(
        "{label}: passed={} gates={:?} world_kind={} confidence={:?} world={:?}",
        report.passed, report.failed_gates, report.world_kind, report.confidence, report.world
    );
    println!("  optimization={:?}", report.optimization);
    println!("  world_evidence={:?}", report.world_evidence);
    println!("  cross_camera={:?}", report.cross_camera);
    for (camera, stats) in &report.leave_one_out {
        println!("  leave_one_out_camera={} stats={stats:?}", camera.index);
    }
    if report.cameras.len() < 2 {
        return None;
    }
    let mut models = Vec::new();
    let mut truth_models = Vec::new();
    for camera in &report.cameras {
        let c = camera.camera.index as usize;
        models.push(camera.model);
        truth_models.push(fixture.models[c]);
        let truth = fixture.models[c];
        let true_lag = if fixture.lagged { LAGS[c] } else { 0.0 };
        println!(
            "  camera={c} f_true={:.3} f_fit={:.3} focal_error_pct={:.3} lag_true_ms={:.3} lag_fit_ms={:.3} lag_error_ms={:.3} training={:?} holdout={:?}",
            truth.intrinsics.fx,
            camera.model.intrinsics.fx,
            100.0 * (camera.model.intrinsics.fx / truth.intrinsics.fx - 1.0),
            true_lag * 1000.0,
            camera.lag_s * 1000.0,
            (camera.lag_s - true_lag) * 1000.0,
            camera.training,
            camera.holdout
        );
    }
    let mut recovered = Vec::new();
    let mut truth = Vec::new();
    let mut floor_points = Vec::new();
    for n in 0..120 {
        let t = 1.1 + n as f64 / 120.0 * (fixture.duration - 0.2);
        let pose = body(t);
        for joint in Joint::ALL {
            let target = pose[joint.index()];
            let pixels: Vec<_> = truth_models
                .iter()
                .map(|m| m.project(&target).unwrap())
                .collect();
            if let Some(p) = triangulate(&models, &pixels) {
                if matches!(joint, Joint::LeftHeel | Joint::RightHeel) && target.y < 1e-9 {
                    floor_points.push(p);
                }
                recovered.push(p);
                truth.push(target);
            }
        }
    }
    let fit = similarity(&recovered, &truth);
    let unaligned_rms = (recovered
        .iter()
        .zip(&truth)
        .map(|(a, b)| (a - b).norm_squared())
        .sum::<f64>()
        / recovered.len() as f64)
        .sqrt();
    let floor_rms = (floor_points.iter().map(|p| p.y * p.y).sum::<f64>()
        / floor_points.len().max(1) as f64)
        .sqrt();
    let estimated_floor_up = if floor_points.len() > 3 {
        let mean = floor_points.iter().map(|p| p.coords).sum::<Vec3>() / floor_points.len() as f64;
        let covariance = floor_points
            .iter()
            .map(|p| {
                let d = p.coords - mean;
                d * d.transpose()
            })
            .sum::<Mat3>();
        let eigen = covariance.symmetric_eigen();
        let index = (0..3)
            .min_by(|a, b| eigen.eigenvalues[*a].total_cmp(&eigen.eigenvalues[*b]))
            .unwrap();
        let mut normal = eigen.eigenvectors.column(index).into_owned();
        if normal.y < 0.0 {
            normal = -normal;
        }
        normal
    } else {
        Vec3::y()
    };
    println!(
        "  geometry_only_triangulated_points={} similarity_rms_mm={:.3} metric_unaligned_rms_mm={:.3} recovered_metric_scale_error_pct={:.3} floor_y_rms_mm={:.3} floor_up_error_deg={:.3} world_facing_error_deg={:.3}",
        recovered.len(),
        fit.rms * 1000.0,
        unaligned_rms * 1000.0,
        (1.0 / fit.scale - 1.0) * 100.0,
        floor_rms * 1000.0,
        angle_degrees(estimated_floor_up, Vec3::y()),
        angle_degrees(fit.rotation.transpose() * -Vec3::z(), -Vec3::z())
    );
    for (c, (model, truth_model)) in models.iter().zip(&truth_models).enumerate() {
        let aligned_center =
            fit.rotation * model.extrinsics.center().coords * fit.scale + fit.translation;
        let optical = model.extrinsics.rotation.inverse() * Vec3::z();
        let true_optical = truth_model.extrinsics.rotation.inverse() * Vec3::z();
        println!(
            "  camera={c} center_error_body_world_mm={:.3} center_error_after_similarity_mm={:.3} optical_angle_error_body_world_deg={:.3} optical_angle_error_after_similarity_deg={:.3}",
            (model.extrinsics.center() - truth_model.extrinsics.center()).norm() * 1000.0,
            (aligned_center - truth_model.extrinsics.center().coords).norm() * 1000.0,
            angle_degrees(optical, true_optical),
            angle_degrees(fit.rotation * optical, true_optical)
        );
    }
    let mut max_baseline_error_fraction = 0.0_f64;
    for a in 0..models.len() {
        for b in a + 1..models.len() {
            let distance = (models[a].extrinsics.center() - models[b].extrinsics.center()).norm();
            let true_distance =
                (truth_models[a].extrinsics.center() - truth_models[b].extrinsics.center()).norm();
            max_baseline_error_fraction =
                max_baseline_error_fraction.max((distance / true_distance - 1.0).abs());
            let optical = |m: &CameraModel| m.extrinsics.rotation.inverse() * Vec3::z();
            println!(
                "  pair={a}-{b} distance_true_m={true_distance:.4} distance_fit_m={distance:.4} angle_true_deg={:.3} angle_fit_deg={:.3}",
                angle_degrees(optical(&truth_models[a]), optical(&truth_models[b])),
                angle_degrees(optical(&models[a]), optical(&models[b]))
            );
        }
    }
    Some(Measurements {
        similarity_rms_m: fit.rms,
        noisy_holdout_similarity_rms_m: noisy_holdout_rms(fixture, report),
        scale_error_fraction: (1.0 / fit.scale - 1.0).abs(),
        floor_rms_m: floor_rms,
        up_error_deg: angle_degrees(estimated_floor_up, Vec3::y()),
        max_focal_error_fraction: models
            .iter()
            .zip(&truth_models)
            .map(|(m, t)| (m.intrinsics.fx / t.intrinsics.fx - 1.0).abs())
            .fold(0.0, f64::max),
        max_baseline_error_fraction,
        max_camera_center_error_m: models
            .iter()
            .zip(&truth_models)
            .map(|(m, t)| (m.extrinsics.center() - t.extrinsics.center()).norm())
            .fold(0.0, f64::max),
        max_optical_angle_error_deg: models
            .iter()
            .zip(&truth_models)
            .map(|(m, t)| {
                angle_degrees(
                    m.extrinsics.rotation.inverse() * Vec3::z(),
                    t.extrinsics.rotation.inverse() * Vec3::z(),
                )
            })
            .fold(0.0, f64::max),
        facing_error_deg: angle_degrees(fit.rotation.transpose() * -Vec3::z(), -Vec3::z()),
    })
}
