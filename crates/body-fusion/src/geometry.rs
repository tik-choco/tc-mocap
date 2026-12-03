use crate::{FusionConfig, JointEstimate2D};
use mocap_core::{CameraModel, HostTime, Point3, TrackingMode, TrackingQuality, Vec3};
use nalgebra::{Matrix3, Matrix4, SMatrix, Vector2, Vector4};

#[derive(Clone, Copy)]
pub(crate) struct View {
    pub camera_index: usize,
    pub camera: CameraModel,
    pub estimate: JointEstimate2D,
    pub center: Vec3,
    pub ray: Vec3,
    normalized: Vector2<f64>,
    weight: f64,
}
impl View {
    pub fn new(camera: CameraModel, estimate: JointEstimate2D, camera_weight: f64) -> Self {
        let normalized = camera
            .intrinsics
            .undistort_pixel(estimate.pixel.x, estimate.pixel.y);
        Self {
            camera_index: 0,
            center: camera.extrinsics.center().coords,
            ray: camera.extrinsics.rotation.inverse()
                * Vec3::new(normalized.x, normalized.y, 1.0).normalize(),
            normalized,
            camera,
            weight: estimate.score * camera_weight,
            estimate,
        }
    }
    pub fn is_valid(&self) -> bool {
        self.ray
            .iter()
            .chain(self.normalized.iter())
            .chain(self.center.iter())
            .all(|x| x.is_finite())
            && self.weight.is_finite()
            && self.weight > 0.0
    }

    /// Detection score times camera participation, including its join ramp.
    pub(crate) fn evidence_weight(&self) -> f64 {
        self.weight
    }
}

pub(crate) fn valid_camera(c: &CameraModel) -> bool {
    let i = &c.intrinsics;
    let d = &i.distortion;
    i.size.width > 0
        && i.size.height > 0
        && i.fx > 0.0
        && i.fy > 0.0
        && [i.fx, i.fy, i.cx, i.cy, d.k1, d.k2, d.k3, d.p1, d.p2]
            .iter()
            .all(|x| x.is_finite())
        && c.extrinsics.translation.iter().all(|x| x.is_finite())
        && c.extrinsics.rotation.coords.iter().all(|x| x.is_finite())
        && (c.extrinsics.rotation.norm() - 1.0).abs() < 1e-6
}

fn diversity(a: &View, b: &View) -> f64 {
    a.ray.cross(&b.ray).norm()
}

/// Greedy score/weight/angle diversity selection, always at most four views.
pub(crate) fn select_views(candidates: &[View]) -> [Option<View>; 4] {
    let mut selected = [None; 4];
    let mut indices = [usize::MAX; 4];
    for slot in 0..4 {
        let mut best = None;
        let mut best_score = -1.0;
        for (i, view) in candidates.iter().enumerate() {
            if indices.contains(&i) {
                continue;
            }
            let spread = if slot == 0 {
                1.0
            } else {
                selected[..slot]
                    .iter()
                    .flatten()
                    .map(|old| diversity(old, view))
                    .fold(0.0, f64::max)
            };
            let score = view.weight * (0.05 + spread);
            if score > best_score {
                best = Some(i);
                best_score = score;
            }
        }
        if let Some(i) = best {
            selected[slot] = Some(candidates[i]);
            indices[slot] = i;
        } else {
            break;
        }
    }
    selected
}

pub(crate) fn residual(view: &View, position: Vec3) -> f64 {
    view.camera
        .project(&Point3::from(position))
        .map_or(f64::INFINITY, |p| (p - view.estimate.pixel).norm())
}

/// Weighted homogeneous DLT, accumulating a fixed-size 4x4 normal matrix.
fn dlt(views: &[Option<View>; 4], mask: &[bool; 4]) -> Option<Vec3> {
    let mut normal = Matrix4::zeros();
    let mut count = 0;
    for (i, view) in views.iter().enumerate() {
        let Some(v) = view.filter(|_| mask[i]) else {
            continue;
        };
        let r = v.camera.extrinsics.rotation.to_rotation_matrix();
        let t = v.camera.extrinsics.translation;
        for (coordinate, row) in [(v.normalized.x, 0), (v.normalized.y, 1)] {
            let equation = Vector4::new(
                coordinate * r[(2, 0)] - r[(row, 0)],
                coordinate * r[(2, 1)] - r[(row, 1)],
                coordinate * r[(2, 2)] - r[(row, 2)],
                coordinate * t.z - t[row],
            );
            normal += equation * equation.transpose() * v.weight;
        }
        count += 1;
    }
    if count < 2 || !normal.iter().all(|x| x.is_finite()) {
        return None;
    }
    let eig = normal.symmetric_eigen();
    let index = (0..4).min_by(|a, b| eig.eigenvalues[*a].total_cmp(&eig.eigenvalues[*b]))?;
    let x = eig.eigenvectors.column(index);
    if x[3].abs() < 1e-9 {
        return None;
    }
    let p = Vec3::new(x[0], x[1], x[2]) / x[3];
    if !p.iter().all(|x| x.is_finite()) || p.norm() > 1e5 {
        return None;
    }
    Some(p)
}

#[derive(Clone, Copy)]
pub(crate) struct Measurement {
    pub position: Vec3,
    pub time: HostTime,
    pub quality: TrackingQuality,
    pub mode: TrackingMode,
    pub error_px: f64,
    pub views: u8,
    pub rejected: u8,
    pub inliers: [bool; 4],
}

/// Small detail landmarks usually agree across views. Solve ray intersection first;
/// any inconsistent view takes the same pair-consensus path as body landmarks.
pub(crate) fn triangulate_detail(
    views: &[Option<View>; 4],
    config: &FusionConfig,
) -> Option<Measurement> {
    let count = views.iter().flatten().count();
    if count < 2 {
        return None;
    }
    let mut position = None;
    for _ in 0..2 {
        let mut h = Matrix3::zeros();
        let mut rhs = Vec3::zeros();
        for v in views.iter().flatten() {
            let distance = position.map_or(1.0, |p: Vec3| (p - v.center).norm_squared().max(0.01));
            let plane = (Matrix3::identity() - v.ray * v.ray.transpose()) * (v.weight / distance);
            h += plane;
            rhs += plane * v.center;
        }
        position = h.lu().solve(&rhs);
        if position.is_none() {
            return triangulate(views, config);
        }
    }
    let p = position?;
    if !p.iter().all(|x| x.is_finite()) {
        return None;
    }
    let mut squared = 0.0;
    let mut time = HostTime(i64::MIN);
    let mut angle = 0.0_f64;
    for (i, v) in views.iter().enumerate() {
        let Some(v) = v else {
            continue;
        };
        let error = residual(v, p);
        if !error.is_finite() || error > config.reject_px {
            return triangulate(views, config);
        }
        squared += error * error;
        time = time.max(v.estimate.observation_time);
        for other in views[..i].iter().flatten() {
            angle = angle.max(diversity(v, other).clamp(0.0, 1.0).asin());
        }
    }
    if angle < 1e-5 {
        return None;
    }
    let error_px = (squared / count as f64).sqrt();
    Some(Measurement {
        position: p,
        time,
        quality: if angle < config.min_ray_angle_rad || error_px > config.huber_px * 2.0 {
            TrackingQuality::Degraded
        } else {
            TrackingQuality::Good
        },
        mode: TrackingMode::MultiView,
        error_px,
        views: count as u8,
        rejected: 0,
        inliers: views.map(|v| v.is_some()),
    })
}

/// Pair consensus before DLT prevents one gross outlier from poisoning IRLS.
pub(crate) fn triangulate(views: &[Option<View>; 4], config: &FusionConfig) -> Option<Measurement> {
    let mut best_mask = [false; 4];
    let mut best_count = 0;
    let mut best_cost = f64::INFINITY;
    for a in 0..4 {
        for b in a + 1..4 {
            let (Some(va), Some(vb)) = (views[a], views[b]) else {
                continue;
            };
            if diversity(&va, &vb) < 1e-5 {
                continue;
            }
            let mut pair = [false; 4];
            pair[a] = true;
            pair[b] = true;
            let Some(p) = dlt(views, &pair) else {
                continue;
            };
            let mut mask = [false; 4];
            let (mut count, mut cost) = (0, 0.0);
            for (i, view) in views.iter().enumerate() {
                let Some(v) = view else {
                    continue;
                };
                let error = residual(v, p);
                mask[i] = error <= config.reject_px;
                count += usize::from(mask[i]);
                cost += error.min(config.reject_px).powi(2) * v.weight;
            }
            if count > best_count || (count == best_count && cost < best_cost) {
                best_mask = mask;
                best_count = count;
                best_cost = cost;
            }
        }
    }
    if best_count < 2 {
        return None;
    }
    let mut p = dlt(views, &best_mask)?;
    // IRLS / Huber Gauss-Newton in normalised, undistorted camera coordinates.
    // Intrinsic scale converts residuals to pixel units for consistent robust gates.
    for _ in 0..5 {
        let mut h = Matrix3::zeros();
        let mut gradient = Vec3::zeros();
        for (i, view) in views.iter().enumerate() {
            let Some(v) = view.filter(|_| best_mask[i]) else {
                continue;
            };
            let pc = v.camera.extrinsics.world_to_camera(&Point3::from(p));
            if pc.z <= 1e-6 {
                return None;
            }
            let intrinsic = v.camera.intrinsics;
            let error = Vector2::new(
                (pc.x / pc.z - v.normalized.x) * intrinsic.fx,
                (pc.y / pc.z - v.normalized.y) * intrinsic.fy,
            );
            let huber = (config.huber_px / error.norm().max(1e-9)).min(1.0);
            let jc = SMatrix::<f64, 2, 3>::new(
                intrinsic.fx / pc.z,
                0.0,
                -intrinsic.fx * pc.x / pc.z.powi(2),
                0.0,
                intrinsic.fy / pc.z,
                -intrinsic.fy * pc.y / pc.z.powi(2),
            );
            let j = jc * v.camera.extrinsics.rotation.to_rotation_matrix().matrix();
            h += j.transpose() * j * (v.weight * huber);
            gradient += j.transpose() * error * (v.weight * huber);
        }
        let delta = h.lu().solve(&gradient)?;
        p -= delta;
        if delta.norm() < 1e-6 {
            break;
        }
    }
    let (mut count, mut error, mut time, mut angle) = (0_u8, 0.0, HostTime(i64::MIN), 0.0_f64);
    for i in 0..4 {
        let Some(v) = views[i].filter(|_| best_mask[i]) else {
            continue;
        };
        let e = residual(&v, p);
        if e > config.reject_px || !e.is_finite() {
            best_mask[i] = false;
            continue;
        }
        count += 1;
        error += e * e;
        time = time.max(v.estimate.observation_time);
        for k in 0..i {
            if let Some(other) = views[k].filter(|_| best_mask[k]) {
                angle = angle.max(diversity(&v, &other).clamp(0.0, 1.0).asin());
            }
        }
    }
    if count < 2 || !p.iter().all(|x| x.is_finite()) {
        return None;
    }
    let error_px = (error / f64::from(count)).sqrt();
    Some(Measurement {
        position: p,
        time,
        error_px,
        views: count,
        rejected: views.iter().flatten().count() as u8 - count,
        inliers: best_mask,
        mode: TrackingMode::MultiView,
        quality: if angle < config.min_ray_angle_rad || error_px > config.huber_px * 2.0 {
            TrackingQuality::Degraded
        } else {
            TrackingQuality::Good
        },
    })
}
