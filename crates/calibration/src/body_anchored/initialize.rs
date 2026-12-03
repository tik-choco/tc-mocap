//! Body correspondences determine camera geometry only up to a similarity.
//! This initializer deliberately leaves metric scale to the explicit height prior.
use super::{BONES, Camera, Estimate, Sample, interpolate, triangulate, undistort};
use crate::{geometry::percentile, pnp::solve_pnp};
use mocap_core::{CameraModel, Distortion, Extrinsics, Intrinsics, Mat3, Point3, Quat, Vec3};
use nalgebra::{SMatrix, SVector, SymmetricEigen, Vector2};

type Match = (Vector2<f64>, Vector2<f64>);
type Body = [Option<Point3>; 25];

struct Seed {
    a: usize,
    b: usize,
    models: [CameraModel; 2],
    lag: f64,
    score: f64,
}

pub(super) fn initialize(cameras: &[Camera], samples: &[Sample]) -> Option<Estimate> {
    if cameras.len() < 2 || samples.len() < 4 {
        return None;
    }
    let mut seeds = Vec::new();
    for a in 0..cameras.len() {
        for b in a + 1..cameras.len() {
            if let Some(seed) = pair(cameras, samples, a, b) {
                seeds.push(seed);
            }
        }
    }
    seeds.sort_by(|a, b| a.score.total_cmp(&b.score));
    // A good pair need not see every other camera. Try alternate connected seeds.
    for seed in seeds {
        if let Some(estimate) = complete(cameras, samples, seed) {
            return Some(estimate);
        }
    }
    None
}

fn hypotheses(camera: &Camera) -> Vec<Intrinsics> {
    if let Some(known) = camera.known {
        return vec![known];
    }
    // Intermediate focal hypotheses reduce the projective distortion that LM
    // would otherwise try to absorb into radial distortion from a coarse seed.
    [
        0.65_f64,
        (0.65_f64 * 0.9).sqrt(),
        0.9,
        (0.9_f64 * 1.2).sqrt(),
        1.2,
        (1.2_f64 * 1.6).sqrt(),
        1.6,
    ]
    .into_iter()
    .map(|ratio| Intrinsics {
        size: camera.size,
        fx: f64::from(camera.size.width) * ratio,
        fy: f64::from(camera.size.width) * ratio,
        cx: (f64::from(camera.size.width) - 1.0) * 0.5,
        cy: (f64::from(camera.size.height) - 1.0) * 0.5,
        distortion: Distortion::default(),
        revision: 1,
    })
    .collect()
}

fn ideal_pixel(camera: &Camera, pixel: Vector2<f64>) -> Option<Vector2<f64>> {
    if !pixel.iter().all(|x| x.is_finite()) {
        return None;
    }
    let scale = 720.0 / f64::from(camera.size.height);
    let Some(k) = camera.known else {
        return Some(pixel * scale);
    };
    let n = undistort(&k, pixel)?;
    Some(Vector2::new(k.fx * n.x + k.cx, k.fy * n.y + k.cy) * scale)
}

fn matches(cameras: &[Camera], samples: &[Sample], a: usize, b: usize, lag: f64) -> Vec<Match> {
    let mut result = Vec::new();
    for sample in samples {
        let other = interpolate(&cameras[b], sample.time + lag);
        for (left, right) in sample.pixels[a].iter().zip(other) {
            if let (Some(left), Some(right)) = (left, right)
                && let (Some(left), Some(right)) = (
                    ideal_pixel(&cameras[a], *left),
                    ideal_pixel(&cameras[b], right),
                )
            {
                result.push((left, right));
            }
        }
    }
    result
}

fn pair(cameras: &[Camera], samples: &[Sample], a: usize, b: usize) -> Option<Seed> {
    let mut best: Option<(f64, f64, Mat3, Vec<Match>)> = None;
    // Relative offsets between two non-reference cameras can reach 200 ms.
    let limit = if a == 0 { 5 } else { 10 };
    for step in -limit..=limit {
        let lag = f64::from(step) * 0.02;
        consider_lag(cameras, samples, a, b, lag, &mut best);
    }
    let center = best.as_ref()?.1;
    for step in -4..=4 {
        let lag = center + f64::from(step) * 0.004;
        if lag.abs() <= f64::from(limit) * 0.02 + 1e-9 {
            consider_lag(cameras, samples, a, b, lag, &mut best);
        }
    }
    let (_, lag, fundamental, correspondences) = best?;
    let inliers: Vec<_> = correspondences
        .into_iter()
        .filter(|m| sampson(&fundamental, m) < 16.0)
        .collect();
    let mut winner: Option<Seed> = None;
    for ka in hypotheses(&cameras[a]) {
        for kb in hypotheses(&cameras[b]) {
            let essential = matrix(&kb).transpose() * fundamental * matrix(&ka);
            let svd = essential.svd(true, true);
            let (Some(mut u), Some(mut vt)) = (svd.u, svd.v_t) else {
                continue;
            };
            if svd.singular_values[1] < 1e-12 {
                continue;
            }
            let defect = (svd.singular_values[0] - svd.singular_values[1]) / svd.singular_values[1];
            if u.determinant() < 0.0 {
                u.set_column(2, &(-u.column(2)));
            }
            if vt.determinant() < 0.0 {
                vt.set_row(2, &(-vt.row(2)));
            }
            let w = Mat3::new(0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0);
            for r in [u * w * vt, u * w.transpose() * vt] {
                for sign in [-1.0, 1.0] {
                    let models = [
                        CameraModel {
                            intrinsics: ka,
                            extrinsics: Extrinsics::identity(),
                        },
                        CameraModel {
                            intrinsics: kb,
                            extrinsics: Extrinsics {
                                rotation: Quat::from_matrix(&r),
                                translation: u.column(2).into_owned() * sign,
                            },
                        },
                    ];
                    let Some(score) = seed_score(cameras, samples, a, b, lag, &models, &inliers)
                    else {
                        continue;
                    };
                    let score = score + 10.0 * defect;
                    if winner.as_ref().is_none_or(|old| score < old.score) {
                        winner = Some(Seed {
                            a,
                            b,
                            models,
                            lag,
                            score,
                        });
                    }
                }
            }
        }
    }
    winner
}

fn consider_lag(
    cameras: &[Camera],
    samples: &[Sample],
    a: usize,
    b: usize,
    lag: f64,
    best: &mut Option<(f64, f64, Mat3, Vec<Match>)>,
) {
    let points = matches(cameras, samples, a, b, lag);
    if points.len() < 48 {
        return;
    }
    let Some(f) = robust_fundamental(&points) else {
        return;
    };
    let errors: Vec<_> = points.iter().map(|m| sampson(&f, m).sqrt()).collect();
    let inliers = errors.iter().filter(|e| **e < 4.0).count();
    if inliers * 5 < points.len() * 3 {
        return;
    }
    let score = percentile(&errors, 0.5) + percentile(&errors, 0.8) * 0.2;
    if best.as_ref().is_none_or(|old| score < old.0) {
        *best = Some((score, lag, f, points));
    }
}

fn matrix(k: &Intrinsics) -> Mat3 {
    let scale = 720.0 / f64::from(k.size.height);
    Mat3::new(
        k.fx * scale,
        0.0,
        k.cx * scale,
        0.0,
        k.fy * scale,
        k.cy * scale,
        0.0,
        0.0,
        1.0,
    )
}

fn normalized(points: &[Vector2<f64>]) -> Option<(Vec<Vector2<f64>>, Mat3)> {
    let mean = points.iter().fold(Vector2::zeros(), |sum, p| sum + p) / points.len() as f64;
    let rms = (points
        .iter()
        .map(|p| (p - mean).norm_squared())
        .sum::<f64>()
        / points.len() as f64)
        .sqrt();
    if !rms.is_finite() || rms < 1e-6 {
        return None;
    }
    let s = 2.0_f64.sqrt() / rms;
    Some((
        points.iter().map(|p| (p - mean) * s).collect(),
        Mat3::new(s, 0.0, -s * mean.x, 0.0, s, -s * mean.y, 0.0, 0.0, 1.0),
    ))
}

fn fundamental(points: &[Match]) -> Option<Mat3> {
    if points.len() < 8 {
        return None;
    }
    let (a, ta) = normalized(&points.iter().map(|m| m.0).collect::<Vec<_>>())?;
    let (b, tb) = normalized(&points.iter().map(|m| m.1).collect::<Vec<_>>())?;
    let mut gram = SMatrix::<f64, 9, 9>::zeros();
    for (p, q) in a.iter().zip(&b) {
        let row = SVector::<f64, 9>::from_row_slice(&[
            q.x * p.x,
            q.x * p.y,
            q.x,
            q.y * p.x,
            q.y * p.y,
            q.y,
            p.x,
            p.y,
            1.0,
        ]);
        gram += row * row.transpose();
    }
    let eigen = SymmetricEigen::new(gram);
    let mut order = [0, 1, 2, 3, 4, 5, 6, 7, 8];
    order.sort_by(|&a, &b| eigen.eigenvalues[a].total_cmp(&eigen.eigenvalues[b]));
    if eigen.eigenvalues[order[1]] <= eigen.eigenvalues[order[8]] * 1e-10 {
        return None;
    }
    let v = eigen.eigenvectors.column(order[0]);
    let f = Mat3::from_row_slice(v.as_slice());
    let svd = f.svd(true, true);
    let d = Mat3::from_diagonal(&Vec3::new(
        svd.singular_values[0],
        svd.singular_values[1],
        0.0,
    ));
    let f = tb.transpose() * svd.u? * d * svd.v_t? * ta;
    let norm = f.norm();
    (norm.is_finite() && norm > 1e-12).then(|| f / norm)
}

fn sampson(f: &Mat3, pair: &Match) -> f64 {
    let a = Vec3::new(pair.0.x, pair.0.y, 1.0);
    let b = Vec3::new(pair.1.x, pair.1.y, 1.0);
    let fa = f * a;
    let fb = f.transpose() * b;
    let denom = fa.x * fa.x + fa.y * fa.y + fb.x * fb.x + fb.y * fb.y;
    if denom < 1e-20 {
        return f64::INFINITY;
    }
    b.dot(&fa).powi(2) / denom
}

fn indices(count: usize, take: usize, state: &mut u64) -> Vec<usize> {
    let mut result = Vec::with_capacity(take);
    while result.len() < take.min(count) {
        *state = state.wrapping_mul(6364136223846793005).wrapping_add(1);
        let i = ((*state >> 32) as usize) % count;
        if !result.contains(&i) {
            result.push(i);
        }
    }
    result
}

fn robust_fundamental(points: &[Match]) -> Option<Mat3> {
    let mut best: Option<(f64, Mat3)> = None;
    let mut rng = 0x4d4f434150_u64;
    for trial in 0..65 {
        let subset = if trial == 0 {
            points.to_vec()
        } else {
            indices(points.len(), 8, &mut rng)
                .into_iter()
                .map(|i| points[i])
                .collect()
        };
        let Some(f) = fundamental(&subset) else {
            continue;
        };
        let score = points.iter().map(|m| sampson(&f, m).min(16.0)).sum::<f64>();
        if best.as_ref().is_none_or(|b| score < b.0) {
            best = Some((score, f));
        }
        if score < points.len() as f64 * 1e-8 {
            break;
        }
    }
    let mut f = best?.1;
    for _ in 0..3 {
        let inliers: Vec<_> = points
            .iter()
            .copied()
            .filter(|m| sampson(&f, m) < 16.0)
            .collect();
        if inliers.len() < 24 {
            return None;
        }
        f = fundamental(&inliers)?;
    }
    Some(f)
}

fn seed_score(
    cameras: &[Camera],
    samples: &[Sample],
    a: usize,
    b: usize,
    lag: f64,
    models: &[CameraModel; 2],
    inliers: &[Match],
) -> Option<f64> {
    let mut positive = 0;
    let mut angles = Vec::new();
    // Epipolar coordinates use undistorted, 720p-equivalent pixels for every view.
    let mut ideal_models = *models;
    for model in &mut ideal_models {
        model.intrinsics.distortion = Distortion::default();
        let scale = 720.0 / f64::from(model.intrinsics.size.height);
        model.intrinsics.fx *= scale;
        model.intrinsics.fy *= scale;
        model.intrinsics.cx *= scale;
        model.intrinsics.cy *= scale;
    }
    for (left, right) in inliers {
        if let Some(p) = triangulate(&ideal_models, &[Some(*left), Some(*right)])
            && ideal_models
                .iter()
                .all(|m| m.extrinsics.world_to_camera(&p).z > 0.0)
        {
            positive += 1;
            let rays = [
                ideal_models[0].pixel_ray_world(left.x, left.y),
                ideal_models[1].pixel_ray_world(right.x, right.y),
            ];
            angles.push(rays[0].cross(&rays[1]).norm());
        }
    }
    if positive < 48 || positive * 5 < inliers.len() * 4 || percentile(&angles, 0.5) < 0.052 {
        return None;
    }
    let mut bodies = Vec::new();
    let mut errors = Vec::new();
    for sample in samples {
        let other = interpolate(&cameras[b], sample.time + lag);
        let mut body = [None; 25];
        for (joint, point) in body.iter_mut().enumerate() {
            let pixels = [sample.pixels[a][joint], other[joint]];
            if let (Some(left), Some(right)) = (pixels[0], pixels[1])
                && let Some(p) = triangulate(models, &pixels)
                && let (Some(pa), Some(pb)) = (models[0].project(&p), models[1].project(&p))
            {
                let error = ((pa - left).norm() * 720.0 / f64::from(cameras[a].size.height)
                    + (pb - right).norm() * 720.0 / f64::from(cameras[b].size.height))
                    * 0.5;
                if error < 12.0 {
                    *point = Some(p);
                    errors.push(error);
                }
            }
        }
        bodies.push(body);
    }
    let bone_score = bone_variation(&bodies)?;
    Some(percentile(&errors, 0.5) + 30.0 * bone_score)
}

fn bone_variation(bodies: &[Body]) -> Option<f64> {
    let groups = BONES.iter().map(|bone| bone.2).max()? + 1;
    let mut lengths = vec![Vec::new(); groups];
    for body in bodies {
        for &(a, b, group) in BONES {
            if let (Some(a), Some(b)) = (body[a], body[b]) {
                let length = (a - b).norm();
                if length.is_finite() && length > 1e-6 {
                    lengths[group].push(length);
                }
            }
        }
    }
    let mut deviations = Vec::new();
    for group in lengths {
        if group.len() >= 8 {
            let median = percentile(&group, 0.5);
            deviations.extend(group.into_iter().map(|x| (x / median).ln().abs()));
        }
    }
    (deviations.len() >= 40)
        .then(|| percentile(&deviations, 0.5) + 0.3 * percentile(&deviations, 0.8))
}

fn reconstruct(
    cameras: &[Camera],
    samples: &[Sample],
    models: &[Option<CameraModel>],
    lags: &[f64],
) -> Vec<Body> {
    samples
        .iter()
        .map(|sample| {
            let active: Vec<_> = models
                .iter()
                .enumerate()
                .filter_map(|(i, m)| m.map(|m| (i, m)))
                .collect();
            let pixels: Vec<_> = active
                .iter()
                .map(|(i, _)| interpolate(&cameras[*i], sample.time + lags[*i]))
                .collect();
            let models: Vec<_> = active.iter().map(|(_, m)| *m).collect();
            std::array::from_fn(|joint| {
                let observed: Vec<_> = pixels.iter().map(|p| p[joint]).collect();
                triangulate(&models, &observed).filter(|point| {
                    let errors: Vec<_> = models
                        .iter()
                        .zip(&observed)
                        .filter_map(|(m, p)| {
                            p.map(|p| {
                                m.project(point).map_or(f64::INFINITY, |q| {
                                    (q - p).norm() * 720.0 / f64::from(m.intrinsics.size.height)
                                })
                            })
                        })
                        .collect();
                    errors.len() >= 2 && percentile(&errors, 0.5) < 12.0
                })
            })
        })
        .collect()
}

fn complete(cameras: &[Camera], samples: &[Sample], seed: Seed) -> Option<Estimate> {
    let mut models = vec![None; cameras.len()];
    let mut lags = vec![0.0; cameras.len()];
    models[seed.a] = Some(seed.models[0]);
    models[seed.b] = Some(seed.models[1]);
    lags[seed.b] = seed.lag;
    while models.iter().any(Option::is_none) {
        let points = reconstruct(cameras, samples, &models, &lags);
        let mut added = false;
        for i in 0..cameras.len() {
            if models[i].is_some() {
                continue;
            }
            if let Some((model, lag)) = attach(&cameras[i], samples, &points) {
                models[i] = Some(model);
                lags[i] = lag;
                added = true;
            }
        }
        if !added {
            return None;
        }
    }
    let reference_lag = lags[0];
    for lag in &mut lags {
        *lag -= reference_lag;
        if lag.abs() > 0.100_001 {
            return None;
        }
    }
    // Fix the rigid gauge at camera zero. No measured gravity or metric scale is implied.
    let reference = models[0]?.extrinsics;
    for model in models.iter_mut().flatten() {
        model.extrinsics.rotation *= reference.rotation.inverse();
        model.extrinsics.translation -= model.extrinsics.rotation * reference.translation;
    }
    let points = reconstruct(cameras, samples, &models, &lags);
    Some(Estimate {
        models: models.into_iter().collect::<Option<Vec<_>>>()?,
        lags,
        points,
    })
}

fn attach(camera: &Camera, samples: &[Sample], bodies: &[Body]) -> Option<(CameraModel, f64)> {
    let mut best: Option<(f64, CameraModel, f64)> = None;
    for step in -10..=10 {
        attach_at(camera, samples, bodies, f64::from(step) * 0.02, &mut best);
    }
    let center = best.as_ref()?.2;
    for step in -4..=4 {
        let lag = center + f64::from(step) * 0.004;
        if lag.abs() <= 0.2 {
            attach_at(camera, samples, bodies, lag, &mut best);
        }
    }
    best.map(|(_, m, lag)| (m, lag))
}

fn attach_at(
    camera: &Camera,
    samples: &[Sample],
    bodies: &[Body],
    lag: f64,
    best: &mut Option<(f64, CameraModel, f64)>,
) {
    let mut points = Vec::new();
    let mut pixels = Vec::new();
    for (sample, body) in samples.iter().zip(bodies) {
        let observed = interpolate(camera, sample.time + lag);
        for (point, pixel) in body.iter().zip(observed) {
            if let (Some(point), Some(pixel)) = (point, pixel) {
                points.push(*point);
                pixels.push(pixel);
            }
        }
    }
    if points.len() < 48 {
        return;
    }
    for intrinsics in hypotheses(camera) {
        let mut candidate: Option<(f64, CameraModel)> = None;
        let mut rng = 0x504e50_u64;
        for trial in 0..4 {
            let subset = if trial == 0 {
                (0..points.len()).collect()
            } else {
                indices(points.len(), 8, &mut rng)
            };
            let object: Vec<_> = subset.iter().map(|&i| points[i]).collect();
            let image: Vec<_> = subset.iter().map(|&i| pixels[i]).collect();
            let Some(extrinsics) = pnp(&object, &image, &intrinsics) else {
                continue;
            };
            let model = CameraModel {
                intrinsics,
                extrinsics,
            };
            let errors = reprojection(&model, &points, &pixels);
            let score = percentile(&errors, 0.5) + 0.2 * percentile(&errors, 0.8);
            if score.is_finite() && candidate.as_ref().is_none_or(|c| score < c.0) {
                candidate = Some((score, model));
            }
            if score < 0.5 && percentile(&errors, 0.95) < 1.0 {
                break;
            }
        }
        let Some((_, mut model)) = candidate else {
            continue;
        };
        for _ in 0..2 {
            let errors = reprojection(&model, &points, &pixels);
            if percentile(&errors, 0.95) < 1e-6 {
                break;
            }
            let threshold = (percentile(&errors, 0.5) * 3.0).clamp(4.0, 16.0);
            let keep: Vec<_> = errors
                .iter()
                .enumerate()
                .filter(|(_, e)| **e < threshold)
                .map(|(i, _)| i)
                .collect();
            if keep.len() < 32 {
                break;
            }
            let object: Vec<_> = keep.iter().map(|&i| points[i]).collect();
            let image: Vec<_> = keep.iter().map(|&i| pixels[i]).collect();
            if let Some(extrinsics) = pnp(&object, &image, &intrinsics) {
                model.extrinsics = extrinsics;
            }
        }
        let errors = reprojection(&model, &points, &pixels);
        let score = percentile(&errors, 0.5) + 0.2 * percentile(&errors, 0.8);
        if percentile(&errors, 0.8) < 16.0 && best.as_ref().is_none_or(|b| score < b.0) {
            *best = Some((score, model, lag));
        }
    }
}

fn reprojection(model: &CameraModel, points: &[Point3], pixels: &[Vector2<f64>]) -> Vec<f64> {
    points
        .iter()
        .zip(pixels)
        .map(|(p, q)| {
            model.project(p).map_or(f64::INFINITY, |p| {
                (p - q).norm() * 720.0 / f64::from(model.intrinsics.size.height)
            })
        })
        .collect()
}

fn pnp(points: &[Point3], pixels: &[Vector2<f64>], k: &Intrinsics) -> Option<Extrinsics> {
    // Use the converged Newton inverse also for PnP initialization. The generic
    // PnP solver's fixed-point inverse is insufficient for some wide lenses.
    // Bound the iterative pose solve, while spreading the sample over time and
    // joints. Candidate selection and trimming still evaluate every match.
    let selected: Vec<_> = (0..points.len().min(96))
        .map(|i| i * points.len() / points.len().min(96))
        .collect();
    let object: Vec<_> = selected.iter().map(|&i| points[i]).collect();
    let ideal: Option<Vec<_>> = selected
        .iter()
        .map(|&i| {
            let n = undistort(k, pixels[i])?;
            Some(Vector2::new(k.fx * n.x + k.cx, k.fy * n.y + k.cy))
        })
        .collect();
    let mut undistorted = *k;
    undistorted.distortion = Distortion::default();
    solve_pnp(&object, &ideal?, &undistorted).ok()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalized_ransac_recovers_geometry_with_bad_correspondences() {
        let size = mocap_core::ImageSize {
            width: 1280,
            height: 720,
        };
        let k = Intrinsics {
            size,
            fx: 930.0,
            fy: 910.0,
            cx: 639.5,
            cy: 359.5,
            distortion: Distortion::default(),
            revision: 1,
        };
        let first = CameraModel {
            intrinsics: k,
            extrinsics: Extrinsics::identity(),
        };
        let second = CameraModel {
            intrinsics: k,
            extrinsics: Extrinsics {
                rotation: Quat::from_euler_angles(0.02, -0.3, 0.04),
                translation: Vec3::new(1.0, 0.05, 0.1),
            },
        };
        let clean: Vec<_> = (0..150)
            .map(|index| {
                let t = f64::from(index);
                let point = Point3::new(
                    0.6 * (t * 0.71).sin(),
                    0.8 * (t * 0.39).cos(),
                    2.8 + 0.7 * (t * 0.13).sin(),
                );
                (
                    first.project(&point).unwrap(),
                    second.project(&point).unwrap(),
                )
            })
            .collect();
        let mut observed = clean.clone();
        for (index, (_, right)) in observed.iter_mut().enumerate() {
            if index % 5 == 0 {
                *right += Vector2::new(80.0, -45.0);
            }
        }
        let f = robust_fundamental(&observed).unwrap();
        assert!(clean.iter().all(|pair| sampson(&f, pair).sqrt() < 1e-5));
        assert_eq!(f, robust_fundamental(&observed).unwrap());
    }

    #[test]
    fn coincident_image_correspondences_are_rejected() {
        let points = vec![(Vector2::new(500.0, 300.0), Vector2::new(700.0, 310.0)); 100];
        assert!(robust_fundamental(&points).is_none());
    }
}
