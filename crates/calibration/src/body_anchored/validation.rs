use super::*;

pub(super) fn progress(s: &BodyAnchoredCalibration) -> Vec<BodyAnchoredProgress> {
    s.cameras
        .iter()
        .enumerate()
        .map(|(index, c)| {
            let mut min = Vector2::new(f64::INFINITY, f64::INFINITY);
            let mut max = Vector2::new(f64::NEG_INFINITY, f64::NEG_INFINITY);
            let mut traces: [Vec<Vector2<f64>>; JOINTS] = std::array::from_fn(|_| Vec::new());
            let mut usable = 0;
            for frame in &c.frames {
                if frame.pixels.iter().flatten().count() >= 12 {
                    usable += 1;
                }
                for (j, p) in frame.pixels.iter().enumerate() {
                    if let Some(p) = p {
                        min = min.inf(p);
                        max = max.sup(p);
                        traces[j].push(*p);
                    }
                }
            }
            let coverage = if min.x.is_finite() {
                ((max.x - min.x) * (max.y - min.y) / (width(c) * c.size.height as f64))
                    .clamp(0.0, 1.0)
            } else {
                0.0
            };
            let motion = traces
                .iter()
                .filter(|t| t.len() >= 4)
                .map(|t| {
                    let mean = t.iter().copied().sum::<Vector2<f64>>() / t.len() as f64;
                    (t.iter().map(|p| (p - mean).norm_squared()).sum::<f64>() / t.len() as f64)
                        .sqrt()
                        / width(c)
                })
                .fold(0.0_f64, f64::max);
            let pair_overlap = s
                .cameras
                .iter()
                .enumerate()
                .filter(|(j, _)| *j != index)
                .map(|(_, other)| {
                    let count = c
                        .frames
                        .iter()
                        .filter(|f| {
                            let p = interpolate(other, f.time);
                            p.iter()
                                .zip(&f.pixels)
                                .filter(|(a, b)| a.is_some() && b.is_some())
                                .count()
                                >= 12
                        })
                        .count();
                    (other.id, count)
                })
                .collect();
            let hint = if usable < s.config.min_shared_frames {
                BodyAnchoredHint::CollectMore
            } else if coverage < s.config.min_coverage_fraction {
                BodyAnchoredHint::WalkInFullView
            } else if motion < s.config.min_motion_fraction {
                BodyAnchoredHint::SwingArms
            } else {
                BodyAnchoredHint::Ready
            };
            BodyAnchoredProgress {
                camera: c.id,
                frames: c.frames.len(),
                usable_frames: usable,
                duration_s: c
                    .frames
                    .first()
                    .zip(c.frames.last())
                    .map_or(0.0, |(a, b)| b.time - a.time),
                coverage_percent: coverage * 100.0,
                motion_fraction: motion,
                pair_overlap,
                hint,
            }
        })
        .collect()
}

fn samples(cameras: &[Camera], start: f64, end: f64, limit: usize) -> Vec<Sample> {
    let candidates: Vec<_> = cameras[0]
        .frames
        .iter()
        .filter(|f| f.time >= start && f.time <= end)
        .map(|f| Sample {
            time: f.time,
            pixels: cameras.iter().map(|c| interpolate(c, f.time)).collect(),
        })
        .filter(|s| {
            s.pixels
                .iter()
                .filter(|p| p.iter().flatten().count() >= 12)
                .count()
                >= 2
        })
        .collect();
    if candidates.len() <= limit {
        return candidates;
    }
    // One informative frame from each time bin keeps temporal and image coverage.
    let mut selected = Vec::new();
    for bin in 0..limit {
        let range = bin * candidates.len() / limit..(bin + 1) * candidates.len() / limit;
        let best = range.max_by(|&a, &b| {
            let score = |s: &Sample| s.pixels.iter().flat_map(|p| p.iter().flatten()).count();
            score(&candidates[a]).cmp(&score(&candidates[b]))
        });
        if let Some(i) = best {
            selected.push(Sample {
                time: candidates[i].time,
                pixels: candidates[i].pixels.clone(),
            });
        }
    }
    selected
}

fn fail(report: &mut BodyAnchoredReport, gate: BodyAnchoredGate) {
    if !report.failed_gates.contains(&gate) {
        report.failed_gates.push(gate);
    }
}
fn stats(values: &[f64], failed: usize) -> BodyPixelResiduals {
    if values.is_empty() {
        return BodyPixelResiduals {
            samples: 0,
            frames: 0,
            failed,
            unavailable: 0,
            median_px: 0.0,
            p95_px: 0.0,
            rms_px: 0.0,
        };
    }
    BodyPixelResiduals {
        samples: values.len(),
        frames: 0,
        failed,
        unavailable: 0,
        median_px: percentile(values, 0.5),
        p95_px: percentile(values, 0.95),
        rms_px: (values.iter().map(|v| v * v).sum::<f64>() / values.len() as f64).sqrt(),
    }
}
fn quality(stats: &BodyPixelResiduals, config: BodyAnchoredConfig) -> bool {
    stats.samples >= 60
        && stats.frames >= 8
        && stats.failed * 10 <= stats.samples
        && stats.median_px.is_finite()
        && stats.p95_px.is_finite()
        && stats.rms_px.is_finite()
        && stats.median_px <= config.max_median_px
        && stats.p95_px <= config.max_p95_px
}

fn observable(std: Option<f64>, maximum: f64) -> bool {
    std.is_some_and(|value| value.is_finite() && value >= 0.0 && value <= maximum)
}

fn uncertainty_gates(
    known_intrinsics: bool,
    focal_ratio: f64,
    focal_std: Option<f64>,
    lag_s: f64,
    lag_std: Option<f64>,
    max_focal_relative_std: f64,
) -> Vec<BodyAnchoredGate> {
    let mut gates = Vec::new();
    if !focal_ratio.is_finite()
        || focal_ratio <= 0.0
        || (!known_intrinsics
            && (!(0.4..=2.5).contains(&focal_ratio)
                || !observable(focal_std, max_focal_relative_std)))
    {
        gates.push(BodyAnchoredGate::UnstableFocal);
    }
    if !lag_s.is_finite() || lag_s.abs() > 0.098 || !observable(lag_std, 0.025) {
        gates.push(BodyAnchoredGate::TimeUnobservable);
    }
    gates
}

/// Robust triangulation uses only the supplied views, never an excluded camera.
fn robust_point(models: &[CameraModel], pixels: &[Option<Vector2<f64>>]) -> Option<Point3> {
    let mut best = None;
    for a in 0..models.len() {
        for b in a + 1..models.len() {
            let Some(p) = triangulate(&[models[a], models[b]], &[pixels[a], pixels[b]]) else {
                continue;
            };
            let errors: Vec<_> = models
                .iter()
                .zip(pixels)
                .filter_map(|(m, o)| {
                    o.map(|o| {
                        m.project(&p).map_or(1e6, |q| {
                            (q - o).norm() * 720.0 / m.intrinsics.size.height as f64
                        })
                    })
                })
                .collect();
            let score = percentile(&errors, 0.5);
            if best.as_ref().is_none_or(|(_, s)| score < *s) {
                best = Some((p, score));
            }
        }
    }
    let p = best?.0;
    let inliers: Vec<_> = models
        .iter()
        .zip(pixels)
        .map(|(m, o)| {
            o.filter(|o| {
                m.project(&p).is_some_and(|q| {
                    (q - o).norm() * 720.0 / (m.intrinsics.size.height as f64) < 18.0
                })
            })
        })
        .collect();
    triangulate(models, &inliers)
}

fn residuals(
    cameras: &[Camera],
    samples: &[Sample],
    e: &Estimate,
    training: bool,
    excluded: Option<usize>,
) -> Vec<BodyPixelResiduals> {
    let mut errors = vec![Vec::new(); cameras.len()];
    let mut failed = vec![0; cameras.len()];
    let mut unavailable = vec![0; cameras.len()];
    let mut frames = vec![0; cameras.len()];
    for (f, s) in samples.iter().enumerate() {
        let mut frame_samples = vec![0; cameras.len()];
        let pixels: Vec<_> = cameras
            .iter()
            .enumerate()
            .map(|(c, cam)| interpolate(cam, s.time + e.lags[c]))
            .collect();
        for j in 0..JOINTS {
            let observations: Vec<_> = pixels
                .iter()
                .enumerate()
                .map(|(c, p)| if Some(c) == excluded { None } else { p[j] })
                .collect();
            let point = if training {
                e.points[f][j]
            } else {
                robust_point(&e.models, &observations)
            };
            for c in 0..cameras.len() {
                if excluded.is_some_and(|index| index != c) {
                    continue;
                }
                let Some(pixel) = pixels[c][j] else {
                    continue;
                };
                if (training && point.is_none()) || observations.iter().flatten().count() < 2 {
                    unavailable[c] += 1;
                    continue;
                }
                let residual = point
                    .and_then(|p| e.models[c].project(&p))
                    .map(|p| (p - pixel).norm() * 720.0 / cameras[c].size.height as f64);
                if let Some(r) = residual.filter(|r| r.is_finite()) {
                    errors[c].push(r);
                    frame_samples[c] += 1;
                } else {
                    failed[c] += 1;
                }
            }
        }
        for (c, count) in frame_samples.into_iter().enumerate() {
            frames[c] += usize::from(count >= 6);
        }
    }
    errors
        .iter()
        .zip(failed)
        .enumerate()
        .map(|(c, (e, n))| {
            let mut result = stats(e, n);
            result.unavailable = unavailable[c];
            result.frames = frames[c];
            result
        })
        .collect()
}

// Two-view reprojection alone cannot detect every depth distortion. Compare
// held-out limb lengths with the fitted subject, without imposing body ratios.
fn bone_consistency(cameras: &[Camera], holdout: &[Sample], e: &Estimate) -> bool {
    let lengths: Vec<Vec<f64>> = (0..7)
        .map(|group| {
            e.points
                .iter()
                .flat_map(|body| {
                    BONES
                        .iter()
                        .filter(move |b| b.2 == group)
                        .filter_map(|&(a, b, _)| body[a].zip(body[b]).map(|(a, b)| (a - b).norm()))
                })
                .collect()
        })
        .collect();
    let medians: Vec<_> = lengths.iter().map(|v| percentile(v, 0.5)).collect();
    if lengths.iter().any(|v| v.len() < 8) || medians.iter().any(|v| !v.is_finite() || *v <= 0.0) {
        return false;
    }
    let mut deviations = Vec::new();
    for sample in holdout {
        let pixels: Vec<_> = cameras
            .iter()
            .enumerate()
            .map(|(c, cam)| interpolate(cam, sample.time + e.lags[c]))
            .collect();
        let body: [Option<Point3>; JOINTS] = std::array::from_fn(|j| {
            robust_point(&e.models, &pixels.iter().map(|p| p[j]).collect::<Vec<_>>())
        });
        for &(a, b, group) in BONES {
            if let Some((a, b)) = body[a].zip(body[b]) {
                deviations.push(((a - b).norm() / medians[group] - 1.0).abs());
            }
        }
    }
    deviations.len() >= 60
        && percentile(&deviations, 0.5) <= 0.10
        && percentile(&deviations, 0.95) <= 0.25
}

pub(super) fn solve(s: &BodyAnchoredCalibration) -> BodyAnchoredReport {
    let mut report = BodyAnchoredReport {
        monocular: false,
        assumed_fov: false,
        bone_length_relative_mad: None,
        cameras: Vec::new(),
        leave_one_out: Vec::new(),
        cross_camera: None,
        world: None,
        world_evidence: None,
        optimization: None,
        confidence: match s.cameras.len() {
            0 | 1 => CalibrationConfidence::SingleCameraUnverified,
            2 => CalibrationConfidence::TwoCameraConsistencyOnly,
            _ => CalibrationConfidence::IndependentMultiCamera,
        },
        method: "body_anchored_experimental_v1".into(),
        world_kind: "body_floor".into(),
        failed_gates: Vec::new(),
        passed: false,
    };
    if s.cameras.len() < 2 {
        fail(&mut report, BodyAnchoredGate::TooFewCameras);
    }
    match s.height_m {
        None => fail(&mut report, BodyAnchoredGate::HeightMissing),
        Some(h) if !h.is_finite() || !(0.9..=2.3).contains(&h) => {
            fail(&mut report, BodyAnchoredGate::HeightOutOfRange)
        }
        _ => (),
    }
    if !report.failed_gates.is_empty() {
        return report;
    }
    let start = s
        .cameras
        .iter()
        .filter_map(|c| c.frames.first().map(|f| f.time))
        .fold(f64::NEG_INFINITY, f64::max);
    let end = s
        .cameras
        .iter()
        .filter_map(|c| c.frames.last().map(|f| f.time))
        .fold(f64::INFINITY, f64::min);
    if s.cameras
        .iter()
        .any(|c| c.frames.len() < s.config.min_shared_frames)
        || !start.is_finite()
        || !end.is_finite()
    {
        fail(&mut report, BodyAnchoredGate::TooFewSharedFrames);
        return report;
    }
    let split = start + (end - start) * 0.7;
    let train_cameras: Vec<_> = s
        .cameras
        .iter()
        .map(|c| Camera {
            frames: c
                .frames
                .iter()
                .filter(|f| f.time <= split)
                .cloned()
                .collect(),
            ..c.clone()
        })
        .map(|c| observations::correct_swaps(&c))
        .collect();
    let collect = BodyAnchoredCalibration {
        config: s.config,
        height_m: s.height_m,
        cameras: train_cameras,
    };
    // Training relabelling cannot inspect a neighbour beyond its time split.
    let cleaned = BodyAnchoredCalibration {
        config: s.config,
        height_m: s.height_m,
        cameras: s.cameras.iter().map(observations::correct_swaps).collect(),
    };
    let s = &cleaned;
    for p in progress(&collect) {
        if p.coverage_percent < s.config.min_coverage_fraction * 100.0 {
            fail(&mut report, BodyAnchoredGate::InsufficientCoverage);
        }
        if p.motion_fraction < s.config.min_motion_fraction {
            fail(&mut report, BodyAnchoredGate::InsufficientMotion);
        }
        if p.pair_overlap
            .iter()
            .all(|(_, n)| *n < s.config.min_shared_frames)
        {
            fail(&mut report, BodyAnchoredGate::TooFewSharedFrames);
        }
    }
    let training = samples(&collect.cameras, start + GUARD, split - GUARD, 40);
    let holdout = samples(&s.cameras, split + GUARD, end - GUARD, 20);
    if training.len() < s.config.min_shared_frames.min(40) || holdout.len() < 8 {
        fail(&mut report, BodyAnchoredGate::TooFewSharedFrames);
    }
    if !report.failed_gates.is_empty() {
        return report;
    }
    let Some(mut estimate) = initialize::initialize(&collect.cameras, &training) else {
        fail(&mut report, BodyAnchoredGate::DegenerateGeometry);
        return report;
    };
    let fit = bundle::refine(
        &collect.cameras,
        &training,
        &mut estimate,
        s.config.max_iterations,
    );
    report.optimization = Some(fit.diagnostics.clone());
    if !fit.converged {
        fail(&mut report, BodyAnchoredGate::OptimizerNotConverged);
    }
    for (c, model) in estimate.models.iter().enumerate() {
        let focal = model.intrinsics.fx / width(&s.cameras[c]);
        for gate in uncertainty_gates(
            s.cameras[c].known.is_some(),
            focal,
            fit.focal_std[c],
            estimate.lags[c],
            fit.lag_std[c],
            s.config.max_focal_relative_std,
        ) {
            fail(&mut report, gate);
        }
    }
    let mut angles = Vec::new();
    for skeleton in &estimate.points {
        for p in skeleton.iter().flatten() {
            let rays: Vec<_> = estimate
                .models
                .iter()
                .map(|m| (*p - m.extrinsics.center()).normalize())
                .collect();
            let mut best = 0.0_f64;
            for (a, ray) in rays.iter().enumerate() {
                for other in &rays[a + 1..] {
                    best = best.max(ray.dot(other).abs().clamp(0.0, 1.0).acos().to_degrees());
                }
            }
            angles.push(best);
        }
    }
    if percentile(&angles, 0.5) < 15.0 {
        fail(&mut report, BodyAnchoredGate::DegenerateGeometry);
    }
    let train_stats = residuals(&collect.cameras, &training, &estimate, true, None);
    if !bone_consistency(&s.cameras, &holdout, &estimate) {
        fail(&mut report, BodyAnchoredGate::ResidualTooHigh);
    }
    // Floor/contact evidence uses a denser TRAINING-only reconstruction. The
    // bundle's small, time-stratified sample is not a standing-frame quota.
    estimate.points.clear();
    // Every camera contributes its actual observation times after lag removal.
    // A reference-only grid unnecessarily interpolates all other streams and
    // compounds missing endpoints. Identical times count only once.
    let mut evidence_times: Vec<_> = collect
        .cameras
        .iter()
        .enumerate()
        .flat_map(|(c, camera)| {
            let lag = estimate.lags[c];
            camera.frames.iter().map(move |frame| frame.time - lag)
        })
        .filter(|t| *t >= start + GUARD && *t <= split - GUARD)
        .collect();
    evidence_times.sort_by(f64::total_cmp);
    evidence_times.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    for time in evidence_times {
        let pixels: Vec<_> = collect
            .cameras
            .iter()
            .enumerate()
            .map(|(c, cam)| interpolate(cam, time + estimate.lags[c]))
            .collect();
        estimate.points.push(std::array::from_fn(|j| {
            let observations: Vec<_> = pixels.iter().map(|p| p[j]).collect();
            robust_point(&estimate.models, &observations)
        }));
    }
    let evidence = world::evidence_counts(&estimate);
    report.world_evidence = Some(BodyWorldEvidence {
        upright_frames: evidence[0],
        ear_frames: evidence[1],
        contact_frames: evidence[2],
    });
    match world::normalize(&mut estimate, s.height_m.unwrap_or(1.0)) {
        Ok(world) => report.world = Some(world),
        Err(gate) => {
            fail(&mut report, gate);
            return report;
        }
    }
    let validation_stats = residuals(&s.cameras, &holdout, &estimate, false, None);
    for c in 0..s.cameras.len() {
        if !quality(&train_stats[c], s.config) || !quality(&validation_stats[c], s.config) {
            fail(&mut report, BodyAnchoredGate::ResidualTooHigh);
        }
        let model = estimate.models[c];
        report.cameras.push(BodyCameraCalibration {
            camera: s.cameras[c].id,
            model,
            world_from_camera: Pose3 {
                position: model.extrinsics.center().coords,
                rotation: model.extrinsics.rotation.inverse(),
            },
            lag_s: estimate.lags[c],
            training: train_stats[c].clone(),
            holdout: validation_stats[c].clone(),
            focal_relative_std: fit.focal_std[c],
        });
        if s.cameras.len() >= 3 {
            let stats = residuals(&s.cameras, &holdout, &estimate, false, Some(c)).swap_remove(c);
            if !quality(&stats, s.config) {
                fail(&mut report, BodyAnchoredGate::ResidualTooHigh);
            }
            report.leave_one_out.push((s.cameras[c].id, stats));
        }
    }
    if s.cameras.len() >= 3 {
        let mut distances = Vec::new();
        let mut failed = 0;
        for sample in &holdout {
            let pixels: Vec<_> = s
                .cameras
                .iter()
                .enumerate()
                .map(|(c, cam)| interpolate(cam, sample.time + estimate.lags[c]))
                .collect();
            for j in 0..JOINTS {
                let all: Vec<_> = pixels.iter().map(|p| p[j]).collect();
                if all.iter().flatten().count() < 3 {
                    continue;
                }
                let full = robust_point(&estimate.models, &all);
                for excluded in 0..s.cameras.len() {
                    let mut subset = all.clone();
                    subset[excluded] = None;
                    if let Some((a, b)) = full.zip(robust_point(&estimate.models, &subset)) {
                        distances.push((a - b).norm());
                    } else {
                        failed += 1;
                    }
                }
            }
        }
        if !distances.is_empty() {
            let rms =
                (distances.iter().map(|d| d * d).sum::<f64>() / distances.len() as f64).sqrt();
            let p95 = percentile(&distances, 0.95);
            if rms > 0.08 || p95 > 0.12 || failed * 10 > distances.len() {
                fail(&mut report, BodyAnchoredGate::ResidualTooHigh);
            }
            report.cross_camera = Some(BodyCrossCameraResiduals {
                samples: distances.len(),
                failed,
                rms_m: rms,
                p95_m: p95,
            });
        } else {
            fail(&mut report, BodyAnchoredGate::TooFewSharedFrames);
        }
    }
    report.passed = report.failed_gates.is_empty();
    report
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn two_view_bone_gate_rejects_epipolar_consistent_limb_deformation() {
        use mocap_core::{DeviceId, Distortion, Extrinsics, Quat};
        let k = Intrinsics {
            size: ImageSize {
                width: 1280,
                height: 960,
            },
            fx: 800.0,
            fy: 800.0,
            cx: 640.0,
            cy: 480.0,
            distortion: Distortion::default(),
            revision: 1,
        };
        let models: Vec<_> = [-1.5, 1.5]
            .into_iter()
            .map(|x| CameraModel {
                intrinsics: k,
                extrinsics: Extrinsics {
                    rotation: Quat::identity(),
                    translation: Vec3::new(x, -0.7, 4.0),
                },
            })
            .collect();
        let mut body = [None; JOINTS];
        for (left, right, x, y, z) in [
            (5, 6, 0.20, 1.4, 0.2),
            (7, 8, 0.3, 1.1, 0.15),
            (9, 10, 0.4, 0.85, 0.0),
            (11, 12, 0.12, 0.9, 0.2),
            (13, 14, 0.12, 0.48, 0.1),
            (15, 16, 0.12, 0.08, 0.2),
        ] {
            body[left] = Some(Point3::new(-x, y, z));
            body[right] = Some(Point3::new(x, y, z));
        }
        let estimate = Estimate {
            models,
            lags: vec![0.0; 2],
            points: vec![body; 20],
        };
        for deform in [false, true] {
            let mut observed = body;
            if deform {
                observed[9].as_mut().unwrap().x -= 0.5;
            }
            let cameras: Vec<_> = estimate
                .models
                .iter()
                .enumerate()
                .map(|(c, m)| Camera {
                    id: CameraKey {
                        device: DeviceId::LOCAL,
                        index: c as u32,
                    },
                    size: k.size,
                    known: Some(k),
                    frames: (0..20)
                        .map(|f| Frame {
                            time: 1.0 + f as f64 * 0.03,
                            pixels: observed.map(|p| p.and_then(|p| m.project(&p))),
                        })
                        .collect(),
                })
                .collect();
            let samples = samples(&cameras, 1.0, 2.0, 20);
            assert!(
                residuals(&cameras, &samples, &estimate, false, None)
                    .iter()
                    .all(|s| quality(s, BodyAnchoredConfig::default()))
            );
            assert_eq!(bone_consistency(&cameras, &samples, &estimate), !deform);
        }
    }

    #[test]
    fn fixed_wrong_rotation_and_focal_are_rejected_in_two_and_three_views() {
        use mocap_core::{DeviceId, Distortion, Extrinsics, Quat};
        for count in [2, 3] {
            let intrinsics = Intrinsics {
                size: ImageSize {
                    width: 1280,
                    height: 960,
                },
                fx: 850.0,
                fy: 850.0,
                cx: 639.5,
                cy: 479.5,
                distortion: Distortion::default(),
                revision: 1,
            };
            let models: Vec<_> = (0..count)
                .map(|c| CameraModel {
                    intrinsics,
                    extrinsics: Extrinsics {
                        rotation: Quat::identity(),
                        translation: Vec3::new(c as f64 * -2.0, 0.0, 4.0),
                    },
                })
                .collect();
            let points: Vec<[Option<Point3>; JOINTS]> = (0..30)
                .map(|f| {
                    std::array::from_fn(|j| {
                        Some(Point3::new(
                            (j % 5) as f64 * 0.15 + (f as f64 * 0.3).sin() * 0.4,
                            (j / 5) as f64 * 0.3 - 0.7,
                            (f as f64 * 0.17).cos() * 0.6,
                        ))
                    })
                })
                .collect();
            let cameras: Vec<_> = models
                .iter()
                .enumerate()
                .map(|(c, model)| Camera {
                    id: CameraKey {
                        device: DeviceId::LOCAL,
                        index: c as u32,
                    },
                    size: intrinsics.size,
                    known: Some(intrinsics),
                    frames: points
                        .iter()
                        .enumerate()
                        .map(|(f, p)| Frame {
                            time: f as f64 * 0.03,
                            pixels: p.map(|p| model.project(&p.unwrap())),
                        })
                        .collect(),
                })
                .collect();
            let samples: Vec<_> = cameras[0]
                .frames
                .iter()
                .map(|f| Sample {
                    time: f.time,
                    pixels: cameras.iter().map(|c| interpolate(c, f.time)).collect(),
                })
                .collect();
            let e = Estimate {
                models,
                points,
                lags: vec![0.0; count],
            };
            assert!(
                residuals(&cameras, &samples, &e, false, None)
                    .iter()
                    .all(|s| quality(s, BodyAnchoredConfig::default()))
            );
            for focal_error in [false, true] {
                let mut wrong = e.clone();
                if focal_error {
                    wrong.models[1].intrinsics.fx *= 1.2;
                    wrong.models[1].intrinsics.fy *= 1.2;
                } else {
                    let rotation = Quat::from_euler_angles(10_f64.to_radians(), 0.0, 0.0);
                    wrong.models[1].extrinsics.rotation =
                        rotation * wrong.models[1].extrinsics.rotation;
                    wrong.models[1].extrinsics.translation =
                        rotation * wrong.models[1].extrinsics.translation;
                }
                let excluded = (count >= 3).then_some(1);
                let stats = residuals(&cameras, &samples, &wrong, false, excluded);
                assert!(
                    !quality(&stats[1], BodyAnchoredConfig::default()),
                    "views={count}, focal={focal_error}: {stats:?}"
                );
            }
        }
    }

    #[test]
    fn rejected_intersection_is_not_returned_as_a_robust_fallback() {
        use mocap_core::{Distortion, Extrinsics, Quat};
        let intrinsics = Intrinsics {
            size: ImageSize {
                width: 1280,
                height: 720,
            },
            fx: 850.0,
            fy: 850.0,
            cx: 640.0,
            cy: 360.0,
            distortion: Distortion::default(),
            revision: 1,
        };
        let models = [
            CameraModel {
                intrinsics,
                extrinsics: Extrinsics::identity(),
            },
            CameraModel {
                intrinsics,
                extrinsics: Extrinsics {
                    rotation: Quat::identity(),
                    translation: Vec3::new(-1.0, 0.0, 0.0),
                },
            },
        ];
        let pixels = [
            Some(Vector2::new(640.0, 300.0)),
            Some(Vector2::new(400.0, 500.0)),
        ];
        assert!(triangulate(&models, &pixels).is_some());
        assert!(robust_point(&models, &pixels).is_none());
    }
    #[test]
    fn invalid_residuals_never_pass() {
        let c = BodyAnchoredConfig::default();
        assert!(!quality(&stats(&[], 0), c));
        assert!(!quality(&stats(&[f64::NAN; 100], 0), c));
        assert!(!quality(&stats(&[1.0; 100], 20), c));
        let mut supported = stats(&[1.0; 100], 0);
        assert!(!quality(&supported, c));
        supported.frames = 8;
        assert!(quality(&supported, c));
    }

    #[test]
    fn focal_and_time_uncertainty_fail_closed_independently() {
        for invalid in [
            None,
            Some(f64::NAN),
            Some(f64::INFINITY),
            Some(f64::NEG_INFINITY),
            Some(-0.001),
        ] {
            assert_eq!(
                uncertainty_gates(false, 0.9, invalid, 0.0, Some(0.0), 0.15),
                vec![BodyAnchoredGate::UnstableFocal]
            );
            assert_eq!(
                uncertainty_gates(false, 0.9, Some(0.0), 0.0, invalid, 0.15),
                vec![BodyAnchoredGate::TimeUnobservable]
            );
        }
        assert_eq!(
            uncertainty_gates(false, 0.9, None, 0.0, None, 0.15),
            vec![
                BodyAnchoredGate::UnstableFocal,
                BodyAnchoredGate::TimeUnobservable
            ]
        );
    }

    #[test]
    fn uncertainty_gates_preserve_bounds_and_known_intrinsics() {
        for focal in [0.4, 2.5] {
            for lag in [-0.098, 0.098] {
                assert!(
                    uncertainty_gates(false, focal, Some(0.15), lag, Some(0.025), 0.15).is_empty()
                );
            }
        }
        for focal in [
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            -1.0,
            0.0,
            0.399,
            2.501,
        ] {
            assert_eq!(
                uncertainty_gates(false, focal, Some(0.0), 0.0, Some(0.0), 0.15),
                vec![BodyAnchoredGate::UnstableFocal]
            );
        }
        for lag in [
            f64::NAN,
            f64::INFINITY,
            f64::NEG_INFINITY,
            -0.098_001,
            0.098_001,
        ] {
            assert_eq!(
                uncertainty_gates(false, 0.9, Some(0.0), lag, Some(0.0), 0.15),
                vec![BodyAnchoredGate::TimeUnobservable]
            );
        }
        assert_eq!(
            uncertainty_gates(false, 0.9, Some(0.150_001), 0.0, Some(0.025_001), 0.15),
            vec![
                BodyAnchoredGate::UnstableFocal,
                BodyAnchoredGate::TimeUnobservable
            ]
        );
        // A supplied wide/narrow lens bypasses estimated-focal bounds and covariance.
        assert!(uncertainty_gates(true, 4.0, None, 0.0, Some(0.0), 0.15).is_empty());
        assert_eq!(
            uncertainty_gates(true, f64::NAN, Some(0.0), 0.0, Some(0.0), 0.15),
            vec![BodyAnchoredGate::UnstableFocal]
        );
        assert_eq!(
            uncertainty_gates(true, 4.0, None, 0.0, None, 0.15),
            vec![BodyAnchoredGate::TimeUnobservable]
        );
    }
}
