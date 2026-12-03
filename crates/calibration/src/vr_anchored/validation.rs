use super::*;
use crate::geometry::percentile;
use fit::Estimate;

const HULL_DIRECTIONS: usize = 64;

#[derive(Default)]
struct MotionStatistics {
    count: usize,
    position_mean: Vec3,
    position_scatter: Mat3,
    rotation_mean: Mat3,
    rotation_scatter: Mat3,
}

impl MotionStatistics {
    fn push(&mut self, pose: Pose3) {
        self.count += 1;
        let n = self.count as f64;
        let position_delta = pose.position - self.position_mean;
        self.position_mean += position_delta / n;
        self.position_scatter += position_delta * position_delta.transpose() * ((n - 1.0) / n);
        let rotation = pose.rotation.to_rotation_matrix();
        let rotation_delta = rotation.matrix() - self.rotation_mean;
        self.rotation_mean += rotation_delta / n;
        self.rotation_scatter += rotation_delta.transpose() * rotation_delta * ((n - 1.0) / n);
    }

    fn rotation_diversity(&self) -> f64 {
        if self.count < 2 {
            return 0.0;
        }
        (self.rotation_scatter / self.count as f64)
            .symmetric_eigen()
            .eigenvalues
            .min()
            .max(0.0)
            .sqrt()
    }
}

/// Collection-only cache; fitting continues to use the full original data.
pub(super) struct CollectionProgress {
    next_frame: [usize; 3],
    motion: [MotionStatistics; 3],
    first: Option<f64>,
    last: Option<f64>,
    grid: [bool; 16],
    extremes: [Option<Vector2<f64>>; HULL_DIRECTIONS],
}

impl Default for CollectionProgress {
    fn default() -> Self {
        Self {
            next_frame: [0; 3],
            motion: Default::default(),
            first: None,
            last: None,
            grid: [false; 16],
            extremes: [None; HULL_DIRECTIONS],
        }
    }
}

// Same eligibility as observations(), without interpolating unused endpoint
// poses or rescanning the interior of an already indexed VR interval.
fn collection_interval_valid(s: &VrAnchoredCalibration, d: usize, start: f64, end: f64) -> bool {
    let vr = &s.vr[d];
    let interpolable = |time: f64| {
        let hi = vr.partition_point(|p| p.received_at.as_secs_f64() < time);
        if vr
            .get(hi)
            .is_some_and(|p| (p.received_at.as_secs_f64() - time).abs() < 1e-10)
        {
            return true;
        }
        hi > 0
            && hi < vr.len()
            && vr[hi].received_at.as_secs_f64() - vr[hi - 1].received_at.as_secs_f64() <= GAP
    };
    if !interpolable(start) || !interpolable(end) {
        return false;
    }
    let lo = vr
        .partition_point(|p| p.received_at.as_secs_f64() < start)
        .saturating_sub(1);
    let hi = vr
        .partition_point(|p| p.received_at.as_secs_f64() <= end)
        .min(vr.len() - 1);
    s.vr_gap_counts[d][lo] == s.vr_gap_counts[d][hi]
}

#[cfg(test)]
mod collection_tests {
    use super::*;

    #[test]
    fn indexed_vr_intervals_match_solver_eligibility_at_gaps_and_boundaries() {
        let mut solver = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
        for n in 0..100 {
            let time = n as f64 * 0.01 + if n >= 40 { 0.1 } else { 0.0 };
            solver
                .push_vr(&VrPoseSample {
                    device: VrDevice::Head,
                    pose: Pose3::identity(),
                    received_at: HostTime::from_secs_f64(time),
                })
                .unwrap();
            for start in [time - 0.201, time - 0.08, time, time + 1e-11, time + 1e-9] {
                for width in [0.0, 0.01, 0.08, 0.402] {
                    assert_eq!(
                        collection_interval_valid(&solver, 0, start, start + width),
                        solver.interval_valid(0, start, start + width)
                    );
                    assert!(!collection_interval_valid(&solver, 1, start, start + width));
                }
            }
        }
    }
}

pub(super) fn collection_progress(s: &VrAnchoredCalibration, c: usize) -> VrAnchoredProgress {
    let camera = &s.cameras[c];
    let mut cache = camera.progress.lock().unwrap_or_else(|e| e.into_inner());
    static DIRECTIONS: std::sync::OnceLock<[Vector2<f64>; HULL_DIRECTIONS]> =
        std::sync::OnceLock::new();
    let directions = DIRECTIONS.get_or_init(|| {
        std::array::from_fn(|i| {
            let angle = std::f64::consts::TAU * i as f64 / HULL_DIRECTIONS as f64;
            Vector2::new(angle.cos(), angle.sin())
        })
    });
    for d in 0..3 {
        while let Some(frame) = camera.frames.get(cache.next_frame[d]) {
            if let Some(pixel) = frame.pixels[d] {
                let end = frame.time + LAG + 0.001;
                // A monotonic VR stream cannot repair an old gap or missing
                // prefix. Only the unbracketed suffix needs to be revisited.
                if s.vr[d]
                    .last()
                    .is_none_or(|p| p.received_at.as_secs_f64() < end)
                {
                    break;
                }
                if collection_interval_valid(s, d, frame.time - LAG - 0.001, end) {
                    let pose = s.interpolate(d, frame.time).expect("valid VR interval");
                    cache.motion[d].push(pose);
                    cache.first = Some(cache.first.map_or(frame.time, |t| t.min(frame.time)));
                    cache.last = Some(cache.last.map_or(frame.time, |t| t.max(frame.time)));
                    let normalized = Vector2::new(
                        pixel.x / f64::from(camera.size.width),
                        pixel.y / f64::from(camera.size.height),
                    );
                    let x = ((normalized.x * 4.0) as usize).min(3);
                    let y = ((normalized.y * 4.0) as usize).min(3);
                    cache.grid[y * 4 + x] = true;
                    for (extreme, direction) in cache.extremes.iter_mut().zip(directions) {
                        if extreme.is_none_or(|p| normalized.dot(direction) > p.dot(direction)) {
                            *extreme = Some(normalized);
                        }
                    }
                }
            }
            cache.next_frame[d] += 1;
        }
    }
    let counts = std::array::from_fn(|d| cache.motion[d].count);
    let motion = cache
        .motion
        .iter()
        .fold(Mat3::zeros(), |sum, m| sum + m.position_scatter)
        / counts.iter().sum::<usize>().max(1) as f64;
    let mut p = VrAnchoredProgress {
        camera: camera.id,
        samples: counts,
        duration_s: cache.first.zip(cache.last).map_or(0.0, |(a, b)| b - a),
        occupied_cells: cache.grid.iter().filter(|v| **v).count(),
        hull_fraction: hull_area(cache.extremes.iter().flatten().copied().collect()),
        principal_std_m: motion.symmetric_eigen().eigenvalues.min().max(0.0).sqrt(),
        depth_ratio: None,
        rotation_diversity: std::array::from_fn(|d| cache.motion[d].rotation_diversity()),
        hint: VrAnchoredHint::CollectMore,
    };
    p.hint = if s.vr.iter().any(|v| v.is_empty()) {
        VrAnchoredHint::NeedVr
    } else if counts[0] < s.config.min_samples_per_device {
        VrAnchoredHint::KeepEarsVisible
    } else if p.occupied_cells < s.config.min_grid_cells
        || p.hull_fraction < s.config.min_hull_fraction
    {
        VrAnchoredHint::MoveHandsToImageEdges
    } else if p.rotation_diversity[0] < s.config.min_rotation_diversity {
        VrAnchoredHint::TurnHead
    } else if p.rotation_diversity[1..]
        .iter()
        .any(|v| *v < s.config.min_rotation_diversity)
    {
        VrAnchoredHint::RotateWrists
    } else if p.principal_std_m < s.config.min_principal_std_m {
        VrAnchoredHint::RaiseAndLowerHands
    } else if p.duration_s < s.config.min_duration_s
        || counts.iter().any(|n| *n < s.config.min_samples_per_device)
    {
        VrAnchoredHint::CollectMore
    } else {
        VrAnchoredHint::Ready
    };
    p
}

pub(super) fn progress(
    s: &VrAnchoredCalibration,
    c: usize,
    obs: &[Observation],
    model: Option<(CameraModel, [Vec3; 3])>,
    lag: f64,
) -> VrAnchoredProgress {
    let samples: Vec<_> = obs.iter().filter(|o| o.camera == c).collect();
    let camera = &s.cameras[c];
    let counts = std::array::from_fn(|d| samples.iter().filter(|o| o.device == d).count());
    let mut motion = Mat3::zeros();
    let rotation_diversity = std::array::from_fn(|d| {
        let poses: Vec<_> = samples
            .iter()
            .filter(|o| o.device == d)
            .filter_map(|o| s.interpolate(d, o.time + lag))
            .map(|mut p| {
                if let Some((_, offsets)) = model {
                    p.position += p.rotation * offsets[d];
                }
                p
            })
            .collect();
        if poses.len() < 2 {
            return 0.0;
        }
        let n = poses.len() as f64;
        let center = poses.iter().fold(Vec3::zeros(), |a, p| a + p.position) / n;
        let mean = poses.iter().fold(Mat3::zeros(), |a, p| {
            a + p.rotation.to_rotation_matrix().matrix()
        }) / n;
        let mut covariance = Mat3::zeros();
        for p in poses {
            let v = p.position - center;
            motion += v * v.transpose();
            let r = p.rotation.to_rotation_matrix().matrix() - mean;
            covariance += r.transpose() * r / n;
        }
        covariance
            .symmetric_eigen()
            .eigenvalues
            .min()
            .max(0.0)
            .sqrt()
    });
    motion /= samples.len().max(1) as f64;
    let principal_std_m = motion.symmetric_eigen().eigenvalues.min().max(0.0).sqrt();
    let mut grid = [false; 16];
    let normalized: Vec<_> = samples
        .iter()
        .map(|o| {
            Vector2::new(
                o.pixel.x / f64::from(camera.size.width),
                o.pixel.y / f64::from(camera.size.height),
            )
        })
        .collect();
    for p in &normalized {
        let x = ((p.x * 4.0) as usize).min(3);
        let y = ((p.y * 4.0) as usize).min(3);
        grid[y * 4 + x] = true;
    }
    let occupied_cells = grid.iter().filter(|x| **x).count();
    let hull_fraction = hull_area(normalized);
    let first = samples.iter().map(|o| o.time).fold(f64::INFINITY, f64::min);
    let last = samples
        .iter()
        .map(|o| o.time)
        .fold(f64::NEG_INFINITY, f64::max);
    let duration_s = if samples.is_empty() {
        0.0
    } else {
        last - first
    };
    let depth_ratio = model.and_then(|(m, offsets)| {
        let depths: Vec<_> = samples
            .iter()
            .filter_map(|o| {
                s.interpolate(o.device, o.time + lag).map(|p| {
                    m.extrinsics
                        .world_to_camera(&Point3::from(p.position + p.rotation * offsets[o.device]))
                        .z
                })
            })
            .collect();
        let min = percentile(&depths, 0.05);
        let max = percentile(&depths, 0.95);
        (min > 0.0 && max.is_finite()).then_some(max / min)
    });
    let hint = if s.vr.iter().any(|v| v.is_empty()) {
        VrAnchoredHint::NeedVr
    } else if counts[0] < s.config.min_samples_per_device {
        VrAnchoredHint::KeepEarsVisible
    } else if occupied_cells < s.config.min_grid_cells || hull_fraction < s.config.min_hull_fraction
    {
        VrAnchoredHint::MoveHandsToImageEdges
    } else if rotation_diversity[0] < s.config.min_rotation_diversity {
        VrAnchoredHint::TurnHead
    } else if rotation_diversity[1..]
        .iter()
        .any(|v| *v < s.config.min_rotation_diversity)
    {
        VrAnchoredHint::RotateWrists
    } else if principal_std_m < s.config.min_principal_std_m {
        VrAnchoredHint::RaiseAndLowerHands
    } else if depth_ratio.is_some_and(|v| v < s.config.min_depth_ratio) {
        VrAnchoredHint::StepCloser
    } else if duration_s < s.config.min_duration_s
        || counts.iter().any(|n| *n < s.config.min_samples_per_device)
    {
        VrAnchoredHint::CollectMore
    } else {
        VrAnchoredHint::Ready
    };
    VrAnchoredProgress {
        camera: camera.id,
        samples: counts,
        duration_s,
        occupied_cells,
        hull_fraction,
        principal_std_m,
        depth_ratio,
        rotation_diversity,
        hint,
    }
}

fn hull_area(mut p: Vec<Vector2<f64>>) -> f64 {
    if p.len() < 3 {
        return 0.0;
    }
    p.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.y.total_cmp(&b.y)));
    p.dedup();
    let cross = |a: Vector2<f64>, b: Vector2<f64>, c: Vector2<f64>| {
        (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
    };
    let mut hull = Vec::new();
    for &v in &p {
        while hull.len() >= 2 && cross(hull[hull.len() - 2], hull[hull.len() - 1], v) <= 0.0 {
            hull.pop();
        }
        hull.push(v);
    }
    let lower = hull.len();
    for &v in p.iter().rev().skip(1) {
        while hull.len() > lower && cross(hull[hull.len() - 2], hull[hull.len() - 1], v) <= 0.0 {
            hull.pop();
        }
        hull.push(v);
    }
    hull.windows(2)
        .map(|w| w[0].x * w[1].y - w[0].y * w[1].x)
        .sum::<f64>()
        .abs()
        * 0.5
}

pub(super) fn collection_gates(
    report: &mut VrAnchoredReport,
    p: &VrAnchoredProgress,
    c: VrAnchoredConfig,
    unknown: bool,
) {
    if unknown
        && (p.occupied_cells < c.min_grid_cells
            || !p.hull_fraction.is_finite()
            || p.hull_fraction < c.min_hull_fraction)
    {
        fail(report, Some(p.camera), VrAnchoredGate::ImageCoverage);
    }
    if !p.principal_std_m.is_finite() || p.principal_std_m < c.min_principal_std_m {
        fail(report, Some(p.camera), VrAnchoredGate::PlanarMotion);
    }
    for (d, gate) in [
        VrAnchoredGate::HeadRotation,
        VrAnchoredGate::LeftWristRotation,
        VrAnchoredGate::RightWristRotation,
    ]
    .into_iter()
    .enumerate()
    {
        if !p.rotation_diversity[d].is_finite()
            || p.rotation_diversity[d] < c.min_rotation_diversity
        {
            fail(report, Some(p.camera), gate);
        }
    }
}

pub(super) fn stats(values: &[(usize, f64)]) -> PixelResiduals {
    let errors: Vec<_> = values.iter().map(|(_, v)| *v).collect();
    PixelResiduals {
        samples: std::array::from_fn(|d| values.iter().filter(|(dev, _)| *dev == d).count()),
        median_px: percentile(&errors, 0.5),
        p95_px: percentile(&errors, 0.95),
        rms_px: (errors.iter().map(|x| x * x).sum::<f64>() / errors.len().max(1) as f64).sqrt(),
        device_median_px: std::array::from_fn(|d| {
            percentile(
                &values
                    .iter()
                    .filter(|(dev, _)| *dev == d)
                    .map(|(_, v)| *v)
                    .collect::<Vec<_>>(),
                0.5,
            )
        }),
        device_p95_px: std::array::from_fn(|d| {
            percentile(
                &values
                    .iter()
                    .filter(|(dev, _)| *dev == d)
                    .map(|(_, v)| *v)
                    .collect::<Vec<_>>(),
                0.95,
            )
        }),
        outliers: std::array::from_fn(|d| {
            values
                .iter()
                .filter(|(dev, v)| *dev == d && *v > 24.0)
                .count()
        }),
    }
}
pub(super) fn residuals(
    s: &VrAnchoredCalibration,
    e: &Estimate,
    obs: &[Observation],
    c: usize,
) -> PixelResiduals {
    stats(
        &obs.iter()
            .filter(|o| o.camera == c)
            .map(|o| {
                (
                    o.device,
                    fit::error(s, e, o).map_or(f64::INFINITY, |r| r.norm()),
                )
            })
            .collect::<Vec<_>>(),
    )
}
pub(super) fn residual_gates(
    report: &mut VrAnchoredReport,
    camera: Option<CameraKey>,
    r: &PixelResiduals,
    c: VrAnchoredConfig,
    holdout: bool,
) {
    if !r.median_px.is_finite()
        || !r.p95_px.is_finite()
        || !r.rms_px.is_finite()
        || r.median_px > c.max_median_px
        || r.p95_px > c.max_p95_px
        || r.device_median_px
            .iter()
            .any(|v| !v.is_finite() || *v > c.max_median_px)
        || r.device_p95_px
            .iter()
            .any(|v| !v.is_finite() || *v > c.max_p95_px)
    {
        fail(
            report,
            camera,
            if holdout {
                VrAnchoredGate::HoldoutResidual
            } else {
                VrAnchoredGate::TrainingResidual
            },
        );
    }
    if (0..3).any(|d| r.outliers[d] as f64 > 0.1 * r.samples[d] as f64) {
        fail(report, camera, VrAnchoredGate::TooManyOutliers);
    }
}

// Damped Newton inversion with a checked pixel round trip. The core fixed-point
// inverse may not converge for strong but still invertible radial distortion.
pub(crate) fn undistort(i: &Intrinsics, pixel: Vector2<f64>) -> Option<Vector2<f64>> {
    let mut p = Vector2::new((pixel.x - i.cx) / i.fx, (pixel.y - i.cy) / i.fy);
    let d = i.distortion;
    for _ in 0..30 {
        let error = i.distort_normalized(p.x, p.y) - pixel;
        if !error.iter().all(|v| v.is_finite()) {
            return None;
        }
        if error.norm() <= 1e-8 {
            return Some(p);
        }
        let (x, y) = (p.x, p.y);
        let r = p.norm_squared();
        let radial = 1.0 + d.k1 * r + d.k2 * r * r + d.k3 * r * r * r;
        let dr = 2.0 * (d.k1 + 2.0 * d.k2 * r + 3.0 * d.k3 * r * r);
        let jacobian = nalgebra::Matrix2::new(
            i.fx * (radial + x * x * dr + 2.0 * d.p1 * y + 6.0 * d.p2 * x),
            i.fx * (x * y * dr + 2.0 * d.p1 * x + 2.0 * d.p2 * y),
            i.fy * (x * y * dr + 2.0 * d.p1 * x + 2.0 * d.p2 * y),
            i.fy * (radial + y * y * dr + 6.0 * d.p1 * y + 2.0 * d.p2 * x),
        );
        let step = jacobian.lu().solve(&error)?;
        let mut fraction = 1.0;
        let mut next = None;
        for _ in 0..12 {
            let trial = p - step * fraction;
            let cost = (i.distort_normalized(trial.x, trial.y) - pixel).norm_squared();
            if cost.is_finite() && cost < error.norm_squared() {
                next = Some(trial);
                break;
            }
            fraction *= 0.5;
        }
        p = next?;
    }
    None
}

// Undistorted ray intersection with no VR target/prior or excluded-view input.
fn triangulate(rays: &[(CameraModel, Vector2<f64>)]) -> Option<Point3> {
    if rays.len() < 2 {
        return None;
    }
    let mut a = Mat3::zeros();
    let mut b = Vec3::zeros();
    for (m, p) in rays {
        let normalized = undistort(&m.intrinsics, *p)?;
        let ray = m.extrinsics.rotation.inverse()
            * Vec3::new(normalized.x, normalized.y, 1.0).normalize();
        if !ray
            .iter()
            .chain(m.extrinsics.center().coords.iter())
            .all(|x| x.is_finite())
        {
            return None;
        }
        let plane = Mat3::identity() - ray * ray.transpose();
        a += plane;
        b += plane * m.extrinsics.center().coords;
    }
    let eig = a.symmetric_eigen().eigenvalues;
    let ratio = eig.min() / eig.max();
    if !ratio.is_finite() || ratio < 0.002 {
        return None;
    }
    let p = Point3::from(a.try_inverse()? * b);
    if !p.coords.iter().all(|v| v.is_finite())
        || rays
            .iter()
            .any(|(m, _)| m.extrinsics.world_to_camera(&p).z <= 0.01)
    {
        return None;
    }
    Some(p)
}

fn pixel_at(samples: &[&Observation], time: f64) -> Option<Vector2<f64>> {
    let hi = samples.partition_point(|o| o.time < time);
    if let Some(o) = samples.get(hi)
        && (o.time - time).abs() < 1e-9
    {
        return Some(o.pixel);
    }
    if hi == 0 || hi == samples.len() {
        return None;
    }
    let (a, b) = (samples[hi - 1], samples[hi]);
    if b.time - a.time > GAP + 1e-9 {
        return None;
    }
    Some(a.pixel.lerp(&b.pixel, (time - a.time) / (b.time - a.time)))
}

pub(super) fn cross_validate(
    s: &VrAnchoredCalibration,
    e: &Estimate,
    hold: &[Observation],
    report: &mut VrAnchoredReport,
) {
    if s.cameras.len() < 2 {
        return;
    }
    let mut series: Vec<[Vec<&Observation>; 3]> = (0..s.cameras.len())
        .map(|_| std::array::from_fn(|_| Vec::new()))
        .collect();
    for o in hold {
        series[o.camera][o.device].push(o);
    }
    for streams in &mut series {
        for stream in streams {
            stream.sort_by(|a, b| a.time.total_cmp(&b.time));
        }
    }
    let mut errors = Vec::new();
    let mut device_samples = [0; 3];
    let mut failures = 0;
    let mut attempts = 0;
    let mut loo: Vec<Vec<(usize, f64)>> = (0..s.cameras.len()).map(|_| Vec::new()).collect();
    let mut loo_attempts = vec![0; s.cameras.len()];
    // Reference times come from the first sorted camera, without residual selection.
    for o in hold.iter().filter(|o| o.camera == 0) {
        attempts += 1;
        let time = o.time + e.lags[0];
        let views: Vec<_> = s
            .cameras
            .iter()
            .enumerate()
            .filter_map(|(c, _)| {
                pixel_at(&series[c][o.device], time - e.lags[c]).map(|p| (c, e.models[c], p))
            })
            .collect();
        let rays: Vec<_> = views.iter().map(|(_, m, p)| (*m, *p)).collect();
        if let Some(point) = triangulate(&rays) {
            if let Some(pose) = s.interpolate(o.device, time) {
                let target = pose.position + pose.rotation * e.offsets[o.device];
                errors.push((point.coords - target).norm());
                device_samples[o.device] += 1;
            } else {
                failures += 1;
            }
        } else {
            failures += 1;
        }
    }
    if s.cameras.len() >= 3 {
        // Each excluded camera contributes its entire own holdout timeline.
        // A small overlap with camera zero cannot masquerade as broad coverage.
        for o in hold {
            let c = o.camera;
            let model = e.models[c];
            let time = o.time + e.lags[c];
            loo_attempts[c] += 1;
            let other: Vec<_> = series
                .iter()
                .enumerate()
                .filter(|(id, _)| *id != c)
                .filter_map(|(id, stream)| {
                    pixel_at(&stream[o.device], time - e.lags[id]).map(|p| (e.models[id], p))
                })
                .collect();
            if let Some(point) = triangulate(&other) {
                let error = model.project(&point).map_or(f64::INFINITY, |p| {
                    (p - o.pixel).norm() * 720.0 / f64::from(model.intrinsics.size.height)
                });
                loo[c].push((o.device, error));
            }
        }
    }
    let rms = (errors.iter().map(|v| v * v).sum::<f64>() / errors.len().max(1) as f64).sqrt();
    let p95 = percentile(&errors, 0.95);
    if device_samples
        .iter()
        .any(|n| *n < s.config.min_samples_per_device)
        || (errors.len() as f64) < attempts as f64 * 0.7
    {
        fail(report, None, VrAnchoredGate::CrossCameraSamples);
    }
    if !p95.is_finite()
        || !rms.is_finite()
        || rms > s.config.max_cross_rms_m
        || p95 > s.config.max_cross_p95_m
    {
        fail(report, None, VrAnchoredGate::CrossCamera3d);
    }
    report.cross_camera = Some(MetricResiduals {
        samples: errors.len(),
        device_samples,
        failed_intersections: failures,
        rms_m: rms,
        p95_m: p95,
    });
    if s.cameras.len() >= 3 {
        for (c, values) in loo.iter().enumerate() {
            let r = stats(values);
            // Two noisy image rays amplify excluded-view residuals; these bounds
            // are deliberately distinct from direct VR reprojection bounds.
            if r.samples
                .iter()
                .any(|n| *n < s.config.min_samples_per_device)
                || (values.len() as f64) < (loo_attempts[c] as f64 * 0.7)
                || !loo_quality(&r, s.config)
            {
                fail(
                    report,
                    Some(s.cameras[c].id),
                    VrAnchoredGate::LeaveOneCameraOut,
                );
            }
            report.leave_one_out.push((s.cameras[c].id, r));
        }
    }
}

fn loo_quality(r: &PixelResiduals, c: VrAnchoredConfig) -> bool {
    r.median_px.is_finite() && r.p95_px.is_finite() && r.rms_px.is_finite()
        && r.median_px<=c.max_median_px*2.0 && r.p95_px<=c.max_p95_px*2.0
        && r.device_median_px.iter().all(|x|x.is_finite() && *x<=c.max_median_px*2.0)
        // A three-view check combines the contamination of three detections.
        // Per-device tails use an explicit 10% budget, retaining every value;
        // the aggregate p95 limit and per-device median remain mandatory.
        && r.device_p95_px.iter().all(|x|x.is_finite())
        && (0..3).all(|d|r.outliers[d] as f64<=0.1*r.samples[d] as f64)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::{DeviceId, Distortion, Extrinsics, Quat};

    #[test]
    fn excluded_camera_cannot_pull_its_own_validation_point() {
        let mut s = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
        let models: Vec<_> = (0..3)
            .map(|c| {
                let intrinsics = Intrinsics {
                    size: ImageSize {
                        width: 1280,
                        height: 720,
                    },
                    fx: 800.0,
                    fy: 800.0,
                    cx: 640.0,
                    cy: 360.0,
                    distortion: Distortion::default(),
                    revision: 1,
                };
                s.add_camera(
                    CameraKey {
                        device: DeviceId::LOCAL,
                        index: c,
                    },
                    1280,
                    720,
                    Some(intrinsics),
                )
                .unwrap();
                CameraModel {
                    intrinsics,
                    extrinsics: Extrinsics {
                        rotation: Quat::identity(),
                        translation: Vec3::new(c as f64 - 1.0, 0.0, 0.0),
                    },
                }
            })
            .collect();
        let mut hold = Vec::new();
        for (c, model) in models.iter().enumerate() {
            for n in 0..50 {
                for d in 0..3 {
                    let point = Point3::new(0.01 * n as f64, 0.1 * d as f64, 3.0);
                    let mut pixel = model.project(&point).unwrap();
                    if c == 0 {
                        pixel.x += 40.0;
                    }
                    hold.push(Observation {
                        camera: c,
                        device: d,
                        time: n as f64 * 0.02,
                        pixel,
                    });
                }
            }
        }
        let estimate = Estimate {
            models,
            offsets: [Vec3::zeros(); 3],
            lags: vec![0.0; 3],
        };
        let mut report = s.solve().unwrap();
        cross_validate(&s, &estimate, &hold, &mut report);
        let r = &report.leave_one_out[0].1;
        assert_eq!(r.samples, [50; 3]);
        assert!((r.median_px - 40.0).abs() < 1e-8);
        assert!((r.rms_px - 40.0).abs() < 1e-8);
    }

    #[test]
    fn invalid_progress_and_ray_geometry_fail_closed() {
        let s = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
        let mut report = s.solve().unwrap();
        let p = VrAnchoredProgress {
            camera: CameraKey {
                device: DeviceId::LOCAL,
                index: 0,
            },
            samples: [50; 3],
            duration_s: 30.0,
            occupied_cells: 16,
            hull_fraction: f64::NAN,
            principal_std_m: f64::NAN,
            depth_ratio: Some(f64::NAN),
            rotation_diversity: [f64::NAN; 3],
            hint: VrAnchoredHint::Ready,
        };
        report.failed_gates.clear();
        collection_gates(&mut report, &p, VrAnchoredConfig::default(), true);
        for gate in [
            VrAnchoredGate::ImageCoverage,
            VrAnchoredGate::PlanarMotion,
            VrAnchoredGate::HeadRotation,
            VrAnchoredGate::LeftWristRotation,
            VrAnchoredGate::RightWristRotation,
        ] {
            assert!(report.failed_gates.iter().any(|f| f.gate == gate));
        }
        let i = Intrinsics {
            size: ImageSize {
                width: 1280,
                height: 720,
            },
            fx: 600.0,
            fy: 600.0,
            cx: 640.0,
            cy: 360.0,
            distortion: Distortion::default(),
            revision: 1,
        };
        let m = CameraModel {
            intrinsics: i,
            extrinsics: Extrinsics::identity(),
        };
        assert!(triangulate(&[(m, Vector2::new(640.0, 360.0)); 2]).is_none());
        assert!(triangulate(&[(m, Vector2::new(f64::NAN, 360.0)); 2]).is_none());
    }

    #[test]
    fn newton_inverse_handles_strong_distortion_and_rejects_nonfinite() {
        let i = Intrinsics {
            size: ImageSize {
                width: 1280,
                height: 720,
            },
            fx: 600.0,
            fy: 600.0,
            cx: 640.0,
            cy: 360.0,
            distortion: Distortion {
                k1: 1.2,
                k2: 0.1,
                p1: 0.003,
                p2: -0.002,
                k3: 0.0,
            },
            revision: 1,
        };
        let truth = Vector2::new(0.64, 0.3);
        let pixel = i.distort_normalized(truth.x, truth.y);
        assert!((0.0..1280.0).contains(&pixel.x) && (0.0..720.0).contains(&pixel.y));
        let old = i.undistort_pixel(pixel.x, pixel.y);
        assert!((i.distort_normalized(old.x, old.y) - pixel).norm() > 0.05);
        let fixed = undistort(&i, pixel).unwrap();
        assert!((fixed - truth).norm() < 1e-9);
        assert!(undistort(&i, Vector2::new(f64::NAN, 0.0)).is_none());
    }
    #[test]
    fn even_one_invalid_direct_projection_is_rejected() {
        let mut values: Vec<_> = (0..300).map(|n| (n % 3, 1.0)).collect();
        values[0].1 = f64::INFINITY;
        let r = stats(&values);
        assert!(r.p95_px.is_finite());
        let mut report = VrAnchoredCalibration::new(VrAnchoredConfig::default())
            .unwrap()
            .solve()
            .unwrap();
        report.failed_gates.clear();
        residual_gates(&mut report, None, &r, VrAnchoredConfig::default(), true);
        assert!(
            report
                .failed_gates
                .iter()
                .any(|f| f.gate == VrAnchoredGate::HoldoutResidual)
        );
    }
    #[test]
    fn invalid_excluded_view_projections_never_pass_nan_quantiles() {
        let invalid: Vec<_> = (0..300).map(|n| (n % 3, f64::INFINITY)).collect();
        assert!(!loo_quality(&stats(&invalid), VrAnchoredConfig::default()));
        let one_bad: Vec<_> = (0..300)
            .map(|n| (n % 3, if n % 3 == 1 { f64::INFINITY } else { 1.0 }))
            .collect();
        assert!(!loo_quality(&stats(&one_bad), VrAnchoredConfig::default()));
    }
    #[test]
    fn hull_is_area_not_bounding_box() {
        let p = vec![
            Vector2::new(0.0, 0.0),
            Vector2::new(1.0, 0.0),
            Vector2::new(0.0, 1.0),
            Vector2::new(0.2, 0.2),
        ];
        assert!((hull_area(p) - 0.5).abs() < 1e-12);
    }
}
