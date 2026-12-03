//! A low-confidence upright/floor initialization for a single static camera.
//!
//! Metric scale is supplied by stature, while depth outside the estimated
//! vertical body plane remains ambiguous. Temporal reprojection checks motion
//! continuity, not independent spatial accuracy. No held-out frame fits a lens,
//! camera pose, floor or reference bone length.
use super::*;
use mocap_core::{Distortion, Extrinsics, Quat};

const EAR_RATIO: f64 = 0.936;
const MIN_STANDING: usize = 12;
const MAX_BONE_DISPERSION: f64 = 0.25;

struct Upright {
    ear: Vec3,
    foot: Vec3,
    right: Vec3,
}

struct Fit {
    model: CameraModel,
    up: Vec3,
    normal: Vec3,
    height: f64,
    origin: Vec3,
    world_rotation: Quat,
    world: BodyWorldConfidence,
    lengths: [Option<f64>; 7],
    dispersion: f64,
}

fn empty() -> BodyAnchoredReport {
    BodyAnchoredReport {
        monocular: true,
        assumed_fov: false,
        bone_length_relative_mad: None,
        cameras: Vec::new(),
        leave_one_out: Vec::new(),
        cross_camera: None,
        world: None,
        world_evidence: None,
        optimization: None,
        confidence: CalibrationConfidence::SingleCameraUnverified,
        method: "body_anchored_monocular_experimental_v1".into(),
        world_kind: "body_floor".into(),
        failed_gates: Vec::new(),
        passed: false,
    }
}

fn fail(report: &mut BodyAnchoredReport, gate: BodyAnchoredGate) {
    if !report.failed_gates.contains(&gate) {
        report.failed_gates.push(gate);
    }
}

fn median(v: &[f64]) -> f64 {
    percentile(v, 0.5)
}

fn mad(v: &[f64], center: f64) -> f64 {
    median(&v.iter().map(|v| (v - center).abs()).collect::<Vec<_>>())
}

fn ray(k: &Intrinsics, p: Vector2<f64>) -> Option<Vec3> {
    let p = undistort(k, p)?;
    Some(Vec3::new(p.x, p.y, 1.0))
}

fn midpoint(p: &[Option<Vec3>; JOINTS], a: Joint, b: Joint) -> Option<Vec3> {
    Some((p[a.index()]? + p[b.index()]?) * 0.5)
}

fn rays(k: &Intrinsics, f: &Frame) -> [Option<Vec3>; JOINTS] {
    f.pixels.map(|p| p.and_then(|p| ray(k, p)))
}

/// Require both straight image-space legs and all four contact landmarks.
/// Depth bending is unobservable in one view; this remains an upright assumption.
fn upright(k: &Intrinsics, f: &Frame) -> Option<Upright> {
    use Joint::*;
    let p = rays(k, f);
    let ear = midpoint(&p, LeftEar, RightEar)?;
    let shoulders = midpoint(&p, LeftShoulder, RightShoulder)?;
    let hips = midpoint(&p, LeftHip, RightHip)?;
    let torso = (shoulders - hips).try_normalize(1e-9)?;
    if (ear - shoulders).dot(&torso) <= 0.0 {
        return None;
    }
    for (hip, knee, ankle) in [
        (LeftHip, LeftKnee, LeftAnkle),
        (RightHip, RightKnee, RightAnkle),
    ] {
        let thigh = (p[hip.index()]? - p[knee.index()]?).try_normalize(1e-9)?;
        let shin = (p[knee.index()]? - p[ankle.index()]?).try_normalize(1e-9)?;
        if thigh.dot(&shin) < 0.97 || shin.dot(&torso) < 0.94 {
            return None;
        }
    }
    let toe = |big: Joint, small: Joint, tip: Joint| {
        midpoint(&p, big, small)
            .or(p[big.index()])
            .or(p[tip.index()])
    };
    let foot = (p[LeftHeel.index()]?
        + p[RightHeel.index()]?
        + toe(LeftBigToe, LeftSmallToe, LeftFootTip)?
        + toe(RightBigToe, RightSmallToe, RightFootTip)?)
        * 0.25;
    let right = (p[RightShoulder.index()]? - p[LeftShoulder.index()]?).try_normalize(1e-9)?;
    if (ear - foot).dot(&torso) < 0.1 {
        return None;
    }
    Some(Upright { ear, foot, right })
}

fn assumed(size: ImageSize, focal: f64) -> Intrinsics {
    Intrinsics {
        size,
        fx: focal,
        fy: focal,
        cx: (size.width as f64 - 1.0) * 0.5,
        cy: (size.height as f64 - 1.0) * 0.5,
        distortion: Distortion::default(),
        revision: 1,
    }
}

/// Up is the common intersection direction of upright ear/foot ray planes.
fn floor(k: Intrinsics, train: &Camera, stature: f64) -> Option<Fit> {
    let standing: Vec<_> = train.frames.iter().filter_map(|f| upright(&k, f)).collect();
    if standing.len() < MIN_STANDING {
        return None;
    }
    // Walking may bend legs while the torso remains upright. Use its moving
    // vertical lines to observe pitch, and reserve standing ear/feet for scale.
    // A persistently leaning torso violates this monocular upright prior.
    let normals: Vec<_> = train
        .frames
        .iter()
        .filter_map(|f| {
            let p = rays(&k, f);
            let shoulder = midpoint(&p, Joint::LeftShoulder, Joint::RightShoulder)?;
            let hip = midpoint(&p, Joint::LeftHip, Joint::RightHip)?;
            ((shoulder - hip).norm() > 0.04).then(|| hip.cross(&shoulder).try_normalize(1e-9))?
        })
        .collect();
    let scatter = normals
        .iter()
        .fold(Mat3::zeros(), |a, n| a + n * n.transpose());
    let eigen = scatter.symmetric_eigen();
    let mut order = [0, 1, 2];
    order.sort_by(|&a, &b| eigen.eigenvalues[a].total_cmp(&eigen.eigenvalues[b]));
    // Parallel image lines cannot identify pitch. Reject instead of inventing
    // a measured gravity direction or silently choosing a camera-height prior.
    if eigen.eigenvalues[order[1]] < normals.len() as f64 * 2e-5 {
        return None;
    }
    let mut up = eigen.eigenvectors.column(order[0]).into_owned();
    if up.y > 0.0 {
        up = -up;
    }
    if -up.y < 0.5 {
        return None;
    }
    let heights: Vec<_> = standing
        .iter()
        .filter_map(|s| {
            let a = s.ear.norm_squared();
            let b = -s.ear.dot(&s.foot);
            let c = s.foot.norm_squared();
            let det = a * c - b * b;
            let x = stature * EAR_RATIO * s.ear.dot(&up);
            let y = -stature * EAR_RATIO * s.foot.dot(&up);
            let head_depth = (x * c - b * y) / det;
            let foot_depth = (a * y - b * x) / det;
            let height = -(s.foot * foot_depth).dot(&up);
            (det > 1e-8 && head_depth > 0.5 && foot_depth > 0.5 && height.is_finite())
                .then_some(height)
        })
        .collect();
    if heights.len() < MIN_STANDING {
        return None;
    }
    let height = median(&heights);
    let dispersion = mad(&heights, height) / stature;
    if !(0.15..=2.8).contains(&height) || dispersion > 0.04 {
        return None;
    }
    let normal = (Vec3::z() - up * up.z).try_normalize(1e-9)?;
    // Anatomical right defines the body's world yaw, independent of camera side.
    let rights: Vec<_> = standing
        .iter()
        .filter_map(|s| (s.right - up * s.right.dot(&up)).try_normalize(1e-9))
        .collect();
    let right_sum = rights.iter().copied().sum::<Vec3>();
    let concentration = right_sum.norm() / rights.len() as f64;
    if concentration < 0.7 {
        return None;
    }
    let right = right_sum.try_normalize(1e-9)?;
    let backward = right.cross(&up).try_normalize(1e-9)?;
    let world_rotation = Quat::from_rotation_matrix(&nalgebra::Rotation3::from_matrix_unchecked(
        Mat3::from_rows(&[right.transpose(), up.transpose(), backward.transpose()]),
    ));
    let feet: Vec<_> = standing
        .iter()
        .filter_map(|s| {
            let depth = -height / s.foot.dot(&up);
            (depth > 0.5 && depth < 12.0).then_some(s.foot * depth)
        })
        .collect();
    if feet.len() < MIN_STANDING {
        return None;
    }
    let origin = Vec3::from_fn(|axis, _| median(&feet.iter().map(|f| f[axis]).collect::<Vec<_>>()));
    // Componentwise medians need not lie exactly on an oblique plane.
    let origin = origin - up * (origin.dot(&up) + height);
    let rotation = world_rotation.inverse();
    let model = CameraModel {
        intrinsics: k,
        extrinsics: Extrinsics {
            rotation,
            translation: origin,
        },
    };
    let mut fit = Fit {
        model,
        up,
        normal,
        height,
        origin,
        world_rotation,
        world: BodyWorldConfidence {
            standing_frames: standing.len(),
            ear_frames: standing.len(),
            contact_frames: standing.len(),
            scale_relative_mad: dispersion,
            floor_mad_m: mad(&heights, height),
            up_spread_deg: median(
                &normals
                    .iter()
                    .map(|n| n.dot(&up).abs().asin().to_degrees())
                    .collect::<Vec<_>>(),
            ),
            facing_concentration: concentration,
            anthropometric_ratio: EAR_RATIO,
        },
        lengths: [None; 7],
        dispersion: f64::INFINITY,
    };
    let lengths = lengths(&fit, &train.frames);
    for (group, values) in lengths.iter().enumerate() {
        if values.len() >= MIN_STANDING {
            fit.lengths[group] = Some(median(values));
        }
    }
    fit.dispersion = bone_dispersion(&fit, &train.frames)?;
    Some(fit)
}

/// Place observed joints on the vertical plane through the current feet.
/// This is deliberately a monocular lift, not recovered arbitrary joint depth.
fn lift(fit: &Fit, f: &Frame) -> Option<[Option<Point3>; JOINTS]> {
    let p = rays(&fit.model.intrinsics, f);
    let feet: Vec<_> = [19, 22, 17, 20, 23, 24]
        .iter()
        .filter_map(|&i| p[i])
        .filter_map(|q| {
            let t = -fit.height / q.dot(&fit.up);
            (t > 0.5 && t < 12.0).then_some(q * t)
        })
        .collect();
    if feet.len() < 2 {
        return None;
    }
    let plane = median(&feet.iter().map(|p| p.dot(&fit.normal)).collect::<Vec<_>>());
    Some(p.map(|p| {
        p.and_then(|q| {
            let depth = plane / q.dot(&fit.normal);
            (depth > 0.5 && depth < 12.0)
                .then(|| Point3::from(fit.world_rotation * (q * depth - fit.origin)))
        })
    }))
}

fn lengths(fit: &Fit, frames: &[Frame]) -> [Vec<f64>; 7] {
    let mut values: [Vec<f64>; 7] = std::array::from_fn(|_| Vec::new());
    for frame in frames {
        if let Some(points) = lift(fit, frame) {
            for &(a, b, group) in BONES {
                if let Some((a, b)) = points[a].zip(points[b]) {
                    let length = (a - b).norm();
                    if length.is_finite() && length > 0.025 {
                        values[group].push(length);
                    }
                }
            }
        }
    }
    values
}

fn bone_dispersion(fit: &Fit, frames: &[Frame]) -> Option<f64> {
    let values = lengths(fit, frames);
    let errors: Vec<_> = values
        .iter()
        .zip(&fit.lengths)
        .filter_map(|(v, length)| Some((v, (*length)?)))
        .filter(|(v, length)| v.len() >= MIN_STANDING && *length > 0.025)
        .map(|(v, length)| {
            median(&v.iter().map(|v| (v - length).abs()).collect::<Vec<_>>()) / length
        })
        .collect();
    (errors.len() >= 5).then(|| percentile(&errors, 0.8))
}

/// Causal constant-velocity predictions from two preceding frames; current
/// pixels are used only to score. The camera/floor never sees holdout input.
fn temporal_residuals(fit: &Fit, frames: &[Frame]) -> BodyPixelResiduals {
    let mut errors = Vec::new();
    let mut failed = 0;
    let mut unavailable = 0;
    let mut scored_frames = 0;
    for window in frames.windows(3) {
        let (a, b, c) = (&window[0], &window[1], &window[2]);
        let (dt, next) = (b.time - a.time, c.time - b.time);
        if dt <= 0.0 || dt > GAP || next > GAP {
            unavailable += c.pixels.iter().flatten().count();
            continue;
        }
        let Some((pa, pb)) = lift(fit, a).zip(lift(fit, b)) else {
            unavailable += c.pixels.iter().flatten().count();
            continue;
        };
        let mut count = 0;
        for j in 0..JOINTS {
            let Some(target) = c.pixels[j] else { continue };
            let Some((a, b)) = pa[j].zip(pb[j]) else {
                unavailable += 1;
                continue;
            };
            let prediction = b + (b - a) * (next / dt);
            if let Some(pixel) = fit.model.project(&prediction) {
                let error =
                    (pixel - target).norm() * 720.0 / fit.model.intrinsics.size.height as f64;
                if error.is_finite() {
                    errors.push(error);
                    count += 1;
                } else {
                    failed += 1;
                }
            } else {
                failed += 1;
            }
        }
        if count >= 6 {
            scored_frames += 1;
        }
    }
    BodyPixelResiduals {
        samples: errors.len(),
        frames: scored_frames,
        failed,
        unavailable,
        median_px: if errors.is_empty() {
            0.0
        } else {
            median(&errors)
        },
        p95_px: if errors.is_empty() {
            0.0
        } else {
            percentile(&errors, 0.95)
        },
        rms_px: if errors.is_empty() {
            0.0
        } else {
            (errors.iter().map(|e| e * e).sum::<f64>() / errors.len() as f64).sqrt()
        },
    }
}

pub(super) fn solve(s: &BodyAnchoredCalibration) -> BodyAnchoredReport {
    let mut report = empty();
    let Some(stature) = s.height_m else {
        fail(&mut report, BodyAnchoredGate::HeightMissing);
        return report;
    };
    if !stature.is_finite() || !(0.9..=2.3).contains(&stature) {
        fail(&mut report, BodyAnchoredGate::HeightOutOfRange);
        return report;
    }
    let camera = &s.cameras[0];
    let Some((start, end)) = camera
        .frames
        .first()
        .zip(camera.frames.last())
        .map(|(a, b)| (a.time, b.time))
    else {
        fail(&mut report, BodyAnchoredGate::TooFewSharedFrames);
        return report;
    };
    let split = start + (end - start) * 0.7;
    let train = Camera {
        frames: camera
            .frames
            .iter()
            .filter(|f| f.time <= split - GUARD)
            .cloned()
            .collect(),
        ..camera.clone()
    };
    let holdout: Vec<_> = camera
        .frames
        .iter()
        .filter(|f| f.time >= split + GUARD)
        .cloned()
        .collect();
    if train.frames.len() < s.config.min_shared_frames || holdout.len() < 10 {
        fail(&mut report, BodyAnchoredGate::TooFewSharedFrames);
        return report;
    }
    let progress = validation::progress(&BodyAnchoredCalibration {
        config: s.config,
        height_m: s.height_m,
        cameras: vec![train.clone()],
    })
    .remove(0);
    if progress.coverage_percent < s.config.min_coverage_fraction * 100.0 {
        fail(&mut report, BodyAnchoredGate::InsufficientCoverage);
    }
    if progress.motion_fraction < s.config.min_motion_fraction {
        fail(&mut report, BodyAnchoredGate::InsufficientMotion);
    }
    let fit = if let Some(k) = camera.known {
        floor(k, &train, stature)
    } else {
        let fallback = width(camera) / (2.0 * 30.0_f64.to_radians().tan());
        let assumed_fit = floor(assumed(camera.size, fallback), &train, stature);
        let mut candidates: Vec<_> = [0.50, 0.65, 0.80, 1.0, 1.25, 1.60, 2.0]
            .iter()
            .filter_map(|factor| {
                floor(
                    assumed(camera.size, width(camera) * factor),
                    &train,
                    stature,
                )
            })
            .collect();
        candidates.sort_by(|a, b| a.dispersion.total_cmp(&b.dispersion));
        // Bone constancy can prefer a focal only when its training-only score
        // has an interior, distinct minimum. Otherwise retain an explicit FOV prior.
        let observable = candidates.first().is_some_and(|best| {
            let focal = best.model.intrinsics.fx / width(camera);
            focal > 0.50
                && focal < 2.0
                && candidates.last().is_some_and(|worst| {
                    worst.dispersion - best.dispersion > 0.025
                        && worst.dispersion > best.dispersion * 1.25
                })
        });
        if observable {
            Some(candidates.remove(0))
        } else {
            report.assumed_fov = true;
            assumed_fit
        }
    };
    let Some(fit) = fit else {
        fail(&mut report, BodyAnchoredGate::FloorUnobservable);
        return report;
    };
    report.world_evidence = Some(BodyWorldEvidence {
        upright_frames: fit.world.standing_frames,
        ear_frames: fit.world.ear_frames,
        contact_frames: fit.world.contact_frames,
    });
    report.world = Some(fit.world.clone());
    let holdout_dispersion = bone_dispersion(&fit, &holdout);
    report.bone_length_relative_mad = holdout_dispersion;
    if fit.dispersion > MAX_BONE_DISPERSION
        || holdout_dispersion.is_none_or(|v| !v.is_finite() || v > MAX_BONE_DISPERSION)
    {
        fail(&mut report, BodyAnchoredGate::ResidualTooHigh);
    }
    let training = temporal_residuals(&fit, &train.frames);
    let validation = temporal_residuals(&fit, &holdout);
    for p in [&training, &validation] {
        if p.samples < 60
            || p.frames < 8
            || p.failed * 10 > p.samples
            || p.median_px > s.config.max_median_px
            || p.p95_px > s.config.max_p95_px
        {
            fail(&mut report, BodyAnchoredGate::ResidualTooHigh);
        }
    }
    report.cameras.push(BodyCameraCalibration {
        camera: camera.id,
        model: fit.model,
        world_from_camera: Pose3 {
            position: fit.model.extrinsics.center().coords,
            rotation: fit.model.extrinsics.rotation.inverse(),
        },
        lag_s: 0.0,
        training,
        holdout: validation,
        focal_relative_std: camera.known.map(|_| 0.0),
    });
    report.passed = report.failed_gates.is_empty();
    report
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::DeviceId;

    fn fixture(known: bool, noise: f64) -> (BodyAnchoredCalibration, CameraModel) {
        let key = CameraKey {
            device: DeviceId::LOCAL,
            index: 0,
        };
        let k = assumed(
            ImageSize {
                width: 1280,
                height: 720,
            },
            900.0,
        );
        let center = Vec3::new(0.0, 1.4, -3.0);
        let forward = (Vec3::new(0.0, 0.9, 0.0) - center).normalize();
        let right = forward.cross(&Vec3::y()).normalize();
        let down = forward.cross(&right);
        let rotation = Quat::from_rotation_matrix(&nalgebra::Rotation3::from_matrix_unchecked(
            Mat3::from_rows(&[right.transpose(), down.transpose(), forward.transpose()]),
        ));
        let model = CameraModel {
            intrinsics: k,
            extrinsics: Extrinsics {
                rotation,
                translation: -(rotation * center),
            },
        };
        let mut solver =
            BodyAnchoredCalibration::new(BodyAnchoredConfig::default(), Some(1.7)).unwrap();
        solver
            .add_camera(key, 1280, 720, known.then_some(k))
            .unwrap();
        for frame in 0..450 {
            let time = frame as f64 / 30.0;
            let shift = Vec3::new(0.7 * (time * 0.8).sin(), 0.0, 0.45 * (time * 0.65).sin());
            let upper_angle = 0.8 * (time * 1.5).sin();
            let lower_angle = upper_angle + 0.45 * (time * 1.1).sin();
            let elbow_x = 0.2 + 0.30 * upper_angle.sin();
            let elbow_y = 1.35 - 0.30 * upper_angle.cos();
            let wrist_x = elbow_x + 0.26 * lower_angle.sin();
            let wrist_y = elbow_y - 0.26 * lower_angle.cos();
            let mut points = Vec::new();
            for (joint, x, y, z) in [
                (Joint::LeftEar, -0.07, 1.7 * EAR_RATIO, 0.0),
                (Joint::RightEar, 0.07, 1.7 * EAR_RATIO, 0.0),
                (Joint::LeftShoulder, -0.2, 1.35, 0.0),
                (Joint::RightShoulder, 0.2, 1.35, 0.0),
                (Joint::LeftElbow, -elbow_x, elbow_y, 0.0),
                (Joint::RightElbow, elbow_x, elbow_y, 0.0),
                (Joint::LeftWrist, -wrist_x, wrist_y, 0.0),
                (Joint::RightWrist, wrist_x, wrist_y, 0.0),
                (Joint::LeftHip, -0.12, 0.9, 0.0),
                (Joint::RightHip, 0.12, 0.9, 0.0),
                (Joint::LeftKnee, -0.12, 0.48, 0.0),
                (Joint::RightKnee, 0.12, 0.48, 0.0),
                (Joint::LeftAnkle, -0.12, 0.08, 0.0),
                (Joint::RightAnkle, 0.12, 0.08, 0.0),
                (Joint::LeftHeel, -0.12, 0.0, 0.08),
                (Joint::RightHeel, 0.12, 0.0, 0.08),
                (Joint::LeftFootTip, -0.12, 0.0, -0.08),
                (Joint::RightFootTip, 0.12, 0.0, -0.08),
            ] {
                let p = model
                    .project(&Point3::from(Vec3::new(x, y, z) + shift))
                    .unwrap();
                let phase = frame as f64 * 3.71 + joint.index() as f64 * 1.19;
                assert!(
                    p.x >= noise && p.x < 1280.0 - noise && p.y >= noise && p.y < 720.0 - noise,
                    "outside image: {joint:?} frame={frame} pixel={p:?}"
                );
                points.push((
                    joint,
                    p.x + noise * phase.sin(),
                    p.y + noise * (phase * 1.7).cos(),
                    1.0,
                ));
            }
            solver
                .push_keypoints(key, HostTime::from_secs_f64(time), &points)
                .unwrap();
        }
        (solver, model)
    }

    #[test]
    fn known_monocular_lens_establishes_low_confidence_floor() {
        for noise in [0.0, 0.5, 1.0] {
            let (solver, truth) = fixture(true, noise);
            let report = solver.solve().unwrap();
            assert!(report.passed, "{:?}", report.failed_gates);
            assert!(report.monocular);
            assert!(!report.assumed_fov);
            assert_eq!(
                report.confidence,
                CalibrationConfidence::SingleCameraUnverified
            );
            assert_eq!(report.cameras[0].model.intrinsics, truth.intrinsics);
            assert!(report.cross_camera.is_none() && report.leave_one_out.is_empty());
            let height_error = (report.cameras[0].model.extrinsics.center().y - 1.4).abs();
            let up_angle = (report.cameras[0].model.extrinsics.rotation * Vec3::y())
                .dot(&(truth.extrinsics.rotation * Vec3::y()))
                .clamp(-1.0, 1.0)
                .acos()
                .to_degrees();
            println!(
                "mono_known noise={noise} height_error_mm={:.3} up_error_deg={up_angle:.3} holdout_p95_px={:.3} bone_mad={:.4}",
                height_error * 1000.0,
                report.cameras[0].holdout.p95_px,
                report.bone_length_relative_mad.unwrap()
            );
            assert!(height_error < 0.12);
            assert!(up_angle < 5.0);
        }
    }

    #[test]
    fn unobservable_focal_uses_explicit_fov_prior() {
        let (solver, _) = fixture(false, 0.0);
        let report = solver.solve().unwrap();
        assert!(report.passed, "{:?}", report.failed_gates);
        assert!(report.assumed_fov);
        assert_eq!(report.cameras[0].focal_relative_std, None);
        assert_eq!(
            report.confidence,
            CalibrationConfidence::SingleCameraUnverified
        );
        println!(
            "mono_assumed height_m={:.4} focal_px={:.3} holdout_p95_px={:.3}",
            report.cameras[0].model.extrinsics.center().y,
            report.cameras[0].model.intrinsics.fx,
            report.cameras[0].holdout.p95_px
        );
    }

    #[test]
    fn temporal_holdout_corruption_cannot_refit_camera() {
        let (mut solver, _) = fixture(true, 0.0);
        let clean = solver.solve().unwrap();
        for (i, f) in solver.cameras[0].frames.iter_mut().enumerate().skip(330) {
            for p in f.pixels.iter_mut().flatten() {
                p.x += if i % 2 == 0 { 40.0 } else { -40.0 };
            }
        }
        let damaged = solver.solve().unwrap();
        assert!(!damaged.passed);
        assert!(
            damaged
                .failed_gates
                .contains(&BodyAnchoredGate::ResidualTooHigh)
        );
        assert_eq!(damaged.cameras[0].model, clean.cameras[0].model);
        assert_eq!(damaged.world, clean.world);
    }

    #[test]
    fn static_sequence_cannot_observe_floor_pitch() {
        let (mut solver, _) = fixture(true, 0.0);
        let pixels = solver.cameras[0].frames[0].pixels;
        for frame in &mut solver.cameras[0].frames {
            frame.pixels = pixels;
        }
        let report = solver.solve().unwrap();
        assert!(!report.passed);
        assert!(
            report
                .failed_gates
                .contains(&BodyAnchoredGate::InsufficientMotion)
        );
        assert!(
            report
                .failed_gates
                .contains(&BodyAnchoredGate::FloorUnobservable)
        );
    }

    #[test]
    fn smooth_holdout_bone_changes_do_not_pass_temporal_gate_alone() {
        let (mut solver, _) = fixture(true, 0.0);
        for frame in solver.cameras[0].frames.iter_mut().skip(330) {
            for (s, e, w) in [(5, 7, 9), (6, 8, 10)] {
                let shoulder = frame.pixels[s].unwrap();
                for j in [e, w] {
                    let point = frame.pixels[j].unwrap();
                    frame.pixels[j] = Some(shoulder + (point - shoulder) * 1.8);
                }
            }
        }
        let report = solver.solve().unwrap();
        assert!(!report.passed);
        assert!(
            report
                .failed_gates
                .contains(&BodyAnchoredGate::ResidualTooHigh)
        );
        assert!(report.bone_length_relative_mad.unwrap() > MAX_BONE_DISPERSION);
    }

    #[test]
    fn missing_contacts_do_not_establish_a_floor() {
        let (mut solver, _) = fixture(true, 0.0);
        for frame in &mut solver.cameras[0].frames {
            for j in 17..JOINTS {
                frame.pixels[j] = None;
            }
        }
        let report = solver.solve().unwrap();
        assert!(!report.passed);
        assert!(
            report
                .failed_gates
                .contains(&BodyAnchoredGate::FloorUnobservable)
        );
        assert!(report.cameras.is_empty());
    }
}
