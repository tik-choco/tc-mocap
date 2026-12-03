//! Normalized Zhang initialization and robust bundle adjustment in source pixels.

use crate::{
    CalibrationError, Result, backend::IntrinsicView, geometry, pnp,
    quality::ReprojectionStatistics,
};
use mocap_core::{CameraModel, Distortion, Extrinsics, ImageSize, Intrinsics, Mat3, Quat, Vec3};
use nalgebra::{DMatrix, DVector, SymmetricEigen, Vector2};

/// Bounded fit options. By default k3 is fixed when fewer than twenty views exist.
#[derive(Debug, Clone, Copy)]
pub struct IntrinsicConfig {
    pub fix_k3: Option<bool>,
    pub huber_delta_px: f64,
    pub max_iterations: usize,
    pub min_corners: usize,
    pub min_tilt_spread_rad: f64,
    pub revision: u32,
}

impl Default for IntrinsicConfig {
    fn default() -> Self {
        Self {
            fix_k3: None,
            huber_delta_px: 1.0,
            max_iterations: 100,
            min_corners: 8,
            min_tilt_spread_rad: 15_f64.to_radians(),
            revision: 1,
        }
    }
}

/// Residuals are unweighted pixels; deviations are local linearized standard errors.
/// They are not calibrated real-world uncertainty intervals.
#[derive(Debug, Clone)]
pub struct IntrinsicResult {
    pub intrinsics: Intrinsics,
    pub view_poses: Vec<Extrinsics>,
    pub per_view_residuals_px: Vec<Vec<f64>>,
    pub rms_px: f64,
    /// Order: fx, fy, cx, cy, k1, k2, p1, p2, k3 (zero when fixed).
    pub parameter_std_deviations: [f64; 9],
    pub k3_fixed: bool,
    pub iterations: usize,
    pub validation_reprojection: Option<ReprojectionStatistics>,
}

/// Fit planar z=0 metric boards without using any validation observations.
pub fn fit_intrinsics(views: &[IntrinsicView], config: IntrinsicConfig) -> Result<IntrinsicResult> {
    if views.len() < 3 {
        return Err(CalibrationError::Degenerate);
    }
    if views.len() > 128
        || config.min_corners < 4
        || config.max_iterations == 0
        || config.max_iterations > 500
        || !config.huber_delta_px.is_finite()
        || config.huber_delta_px <= 0.0
        || !config.min_tilt_spread_rad.is_finite()
        || config.min_tilt_spread_rad <= 0.0
    {
        return Err(CalibrationError::InvalidInput(
            "intrinsic fit configuration",
        ));
    }
    let size = views[0].size;
    if size.width == 0 || size.height == 0 {
        return Err(CalibrationError::InvalidInput("image size"));
    }
    let mut homographies = Vec::new();
    for v in views {
        if v.model_points.len() < config.min_corners {
            return Err(CalibrationError::Degenerate);
        }
        if v.size != size
            || v.model_points.len() != v.image_points.len()
            || v.model_points.len() > 65536
            || !geometry::finite_points(&v.model_points)
            || !v.model_points.iter().all(|p| p.z.abs() < 1e-10)
            || !v.image_points.iter().all(|p| {
                p.iter().all(|x| x.is_finite())
                    && p.x >= 0.0
                    && p.x < size.width as f64
                    && p.y >= 0.0
                    && p.y < size.height as f64
            })
        {
            return Err(CalibrationError::InvalidInput("intrinsic correspondences"));
        }
        geometry::principal(&v.model_points)?;
        let points: Vec<_> = v
            .model_points
            .iter()
            .map(|p| Vector2::new(p.x, p.y))
            .collect();
        homographies.push(homography(&points, &v.image_points)?);
    }
    let mut intrinsics = zhang(&homographies, size, config.revision)?;
    let mut poses: Vec<_> = views
        .iter()
        .map(|v| pnp::solve_pnp(&v.model_points, &v.image_points, &intrinsics))
        .collect::<Result<_>>()?;
    check_tilts(&poses, config.min_tilt_spread_rad)?;
    let fixed = config.fix_k3.unwrap_or(views.len() < 20);
    let n = if fixed { 8 } else { 9 };
    let observation_count = views.iter().map(|v| v.image_points.len()).sum::<usize>();
    if observation_count * 2 <= n + 6 * views.len() {
        return Err(CalibrationError::Degenerate);
    }
    let mut damping: f64 = 1e-3;
    let mut cost = total_cost(views, intrinsics, &poses, config.huber_delta_px)?;
    let mut iterations = 0;
    let mut converged = false;
    for iteration in 0..config.max_iterations {
        iterations = iteration + 1;
        let normal = normal_equations(views, intrinsics, &poses, n, config.huber_delta_px)?;
        let (global_step, pose_steps) = normal.solve(damping)?;
        // An undamped Newton correction is the convergence evidence; damping alone
        // can make steps arbitrarily small even far from an optimum.
        let (correction, local) = normal.solve(0.0)?;
        let correction_norm = correction.norm() + local.iter().map(DVector::norm).sum::<f64>();
        if correction_norm < 1e-7 {
            converged = true;
            break;
        }
        let candidate_i = increment_intrinsics(intrinsics, &global_step);
        let candidate_p: Vec<_> = poses
            .iter()
            .zip(&pose_steps)
            .map(|(&p, s)| increment_pose(p, s))
            .collect();
        if geometry::check_intrinsics(&candidate_i).is_ok()
            && let Ok(candidate_cost) =
                total_cost(views, candidate_i, &candidate_p, config.huber_delta_px)
            && candidate_cost < cost
        {
            let decrease = cost - candidate_cost;
            intrinsics = candidate_i;
            poses = candidate_p;
            cost = candidate_cost;
            damping = (damping / 3.0).max(1e-12);
            if decrease < 1e-10 * (1.0 + cost) && correction_norm < 1e-4 {
                converged = true;
                break;
            }
        } else {
            damping *= 10.0;
            if damping > 1e12 {
                break;
            }
        }
    }
    if !converged {
        return Err(CalibrationError::NumericalFailure);
    }
    check_tilts(&poses, config.min_tilt_spread_rad)?;
    let per_view_residuals_px: Vec<_> = views
        .iter()
        .zip(&poses)
        .map(|(v, &pose)| {
            pnp::reprojection_residuals(&v.model_points, &v.image_points, &intrinsics, pose)
        })
        .collect::<Result<_>>()?;
    let count = per_view_residuals_px.iter().map(Vec::len).sum::<usize>();
    let squared = per_view_residuals_px
        .iter()
        .flatten()
        .map(|r| r * r)
        .sum::<f64>();
    let normal = normal_equations(views, intrinsics, &poses, n, config.huber_delta_px)?;
    let covariance = normal
        .schur(0.0)?
        .0
        .try_inverse()
        .ok_or(CalibrationError::Degenerate)?;
    let dof = count * 2 - n - 6 * views.len();
    let variance = 2.0 * cost / dof as f64;
    let factors = [
        intrinsics.fx,
        intrinsics.fy,
        size.width as f64,
        size.height as f64,
        1.0,
        1.0,
        1.0,
        1.0,
        1.0,
    ];
    let mut deviations = [0.0; 9];
    for i in 0..n {
        if covariance[(i, i)] < 0.0 {
            return Err(CalibrationError::Degenerate);
        }
        deviations[i] = (covariance[(i, i)] * variance).sqrt() * factors[i];
    }
    if !deviations.iter().all(|v| v.is_finite()) {
        return Err(CalibrationError::NumericalFailure);
    }
    Ok(IntrinsicResult {
        intrinsics,
        view_poses: poses,
        per_view_residuals_px,
        rms_px: (squared / count as f64).sqrt(),
        parameter_std_deviations: deviations,
        k3_fixed: fixed,
        iterations,
        validation_reprojection: None,
    })
}

fn check_tilts(poses: &[Extrinsics], minimum: f64) -> Result<()> {
    let normals: Vec<_> = poses.iter().map(|p| p.rotation * Vec3::z()).collect();
    let spread = normals
        .iter()
        .flat_map(|a| {
            normals
                .iter()
                .map(move |b| a.dot(b).clamp(-1.0, 1.0).acos())
        })
        .fold(0.0, f64::max);
    // Also require tilt in both axes: a single family of parallel views cannot
    // constrain the image of the absolute conic.
    let mean = normals
        .iter()
        .fold(Vector2::zeros(), |s, v| s + Vector2::new(v.x, v.y))
        / normals.len() as f64;
    let mut covariance = nalgebra::Matrix2::zeros();
    for v in &normals {
        let d = Vector2::new(v.x, v.y) - mean;
        covariance += d * d.transpose() / normals.len() as f64;
    }
    if spread < minimum || covariance.symmetric_eigen().eigenvalues.min() < 1e-4 {
        return Err(CalibrationError::Degenerate);
    }
    Ok(())
}

fn normalize(points: &[Vector2<f64>]) -> Result<(Vec<Vector2<f64>>, Mat3)> {
    let mean = points.iter().fold(Vector2::zeros(), |s, p| s + p) / points.len() as f64;
    let rms = (points
        .iter()
        .map(|p| (p - mean).norm_squared())
        .sum::<f64>()
        / points.len() as f64)
        .sqrt();
    if !rms.is_finite() || rms < 1e-10 {
        return Err(CalibrationError::Degenerate);
    }
    let s = 2_f64.sqrt() / rms;
    Ok((
        points.iter().map(|p| (p - mean) * s).collect(),
        Mat3::new(s, 0.0, -s * mean.x, 0.0, s, -s * mean.y, 0.0, 0.0, 1.0),
    ))
}

/// Normalized DLT; the second-smallest eigenvalue detects collinear corners.
pub(crate) fn homography(points: &[Vector2<f64>], pixels: &[Vector2<f64>]) -> Result<Mat3> {
    if points.len() < 4 || points.len() != pixels.len() {
        return Err(CalibrationError::Degenerate);
    }
    let (p, tp) = normalize(points)?;
    let (q, tq) = normalize(pixels)?;
    let mut a = DMatrix::zeros(points.len() * 2, 9);
    for (i, (p, q)) in p.iter().zip(&q).enumerate() {
        let rows = [
            [-p.x, -p.y, -1.0, 0.0, 0.0, 0.0, q.x * p.x, q.x * p.y, q.x],
            [0.0, 0.0, 0.0, -p.x, -p.y, -1.0, q.y * p.x, q.y * p.y, q.y],
        ];
        for r in 0..2 {
            for c in 0..9 {
                a[(i * 2 + r, c)] = rows[r][c];
            }
        }
    }
    let null = null_vector(a, 1e-10)?;
    let h = tq.try_inverse().ok_or(CalibrationError::Degenerate)?
        * Mat3::from_row_slice(null.as_slice())
        * tp;
    if h[(2, 2)].abs() < 1e-12 {
        return Err(CalibrationError::Degenerate);
    }
    Ok(h / h[(2, 2)])
}

fn null_vector(a: DMatrix<f64>, tolerance: f64) -> Result<DVector<f64>> {
    let eigen = SymmetricEigen::new(a.transpose() * a);
    let mut order: Vec<_> = (0..eigen.eigenvalues.len()).collect();
    order.sort_by(|&a, &b| eigen.eigenvalues[a].total_cmp(&eigen.eigenvalues[b]));
    if !eigen.eigenvalues.iter().all(|v| v.is_finite())
        || eigen.eigenvalues[order[1]] <= eigen.eigenvalues[order[order.len() - 1]] * tolerance
    {
        return Err(CalibrationError::Degenerate);
    }
    Ok(eigen.eigenvectors.column(order[0]).into_owned())
}

fn zhang(homographies: &[Mat3], size: ImageSize, revision: u32) -> Result<Intrinsics> {
    let mut a = DMatrix::zeros(homographies.len() * 2, 6);
    for (n, h) in homographies.iter().enumerate() {
        let v = |i, j| {
            let x = h.column(i);
            let y = h.column(j);
            DVector::from_vec(vec![
                x[0] * y[0],
                x[0] * y[1] + x[1] * y[0],
                x[1] * y[1],
                x[2] * y[0] + x[0] * y[2],
                x[2] * y[1] + x[1] * y[2],
                x[2] * y[2],
            ])
        };
        // Scale rows to avoid focal-length units dominating the rank test.
        let r0 = v(0, 1);
        let r1 = v(0, 0) - v(1, 1);
        a.set_row(n * 2, &(r0.transpose() / r0.norm()));
        a.set_row(n * 2 + 1, &(r1.transpose() / r1.norm()));
    }
    let mut b = null_vector(a, 1e-12)?;
    if b[0] < 0.0 {
        b = -b;
    }
    let denom = b[0] * b[2] - b[1] * b[1];
    let cy = (b[1] * b[3] - b[0] * b[4]) / denom;
    let lambda = b[5] - (b[3] * b[3] + cy * (b[1] * b[3] - b[0] * b[4])) / b[0];
    let fx = (lambda / b[0]).sqrt();
    let fy = (lambda * b[0] / denom).sqrt();
    let skew = -b[1] * fx * fx * fy / lambda;
    let cx = skew * cy / fy - b[3] * fx * fx / lambda;
    let i = Intrinsics {
        size,
        fx,
        fy,
        cx,
        cy,
        distortion: Distortion::default(),
        revision,
    };
    geometry::check_intrinsics(&i).map_err(|_| CalibrationError::Degenerate)?;
    Ok(i)
}

fn increment_intrinsics(mut i: Intrinsics, s: &DVector<f64>) -> Intrinsics {
    i.fx *= s[0].exp();
    i.fy *= s[1].exp();
    i.cx += s[2] * i.size.width as f64;
    i.cy += s[3] * i.size.height as f64;
    i.distortion.k1 += s[4];
    i.distortion.k2 += s[5];
    i.distortion.p1 += s[6];
    i.distortion.p2 += s[7];
    if s.len() > 8 {
        i.distortion.k3 += s[8];
    }
    i
}

fn increment_pose(mut p: Extrinsics, s: &DVector<f64>) -> Extrinsics {
    p.rotation = Quat::from_scaled_axis(Vec3::new(s[0], s[1], s[2])) * p.rotation;
    p.translation += Vec3::new(s[3], s[4], s[5]);
    p
}

fn residual(v: &IntrinsicView, i: Intrinsics, p: Extrinsics) -> Result<DVector<f64>> {
    let camera = CameraModel {
        intrinsics: i,
        extrinsics: p,
    };
    let mut r = DVector::zeros(v.image_points.len() * 2);
    for (n, (p, q)) in v.model_points.iter().zip(&v.image_points).enumerate() {
        let d = camera
            .project(p)
            .ok_or(CalibrationError::NonPositiveDepth)?
            - q;
        r[2 * n] = d.x;
        r[2 * n + 1] = d.y;
    }
    if !r.iter().all(|v| v.is_finite()) {
        return Err(CalibrationError::NumericalFailure);
    }
    Ok(r)
}

fn total_cost(
    views: &[IntrinsicView],
    i: Intrinsics,
    poses: &[Extrinsics],
    delta: f64,
) -> Result<f64> {
    let mut cost = 0.0;
    for (v, &p) in views.iter().zip(poses) {
        let r = residual(v, i, p)?;
        for r in r.as_slice().chunks_exact(2) {
            let length = r[0].hypot(r[1]);
            cost += if length <= delta {
                0.5 * length * length
            } else {
                delta * (length - 0.5 * delta)
            };
        }
    }
    Ok(cost)
}

struct LocalNormal {
    cross: DMatrix<f64>,
    pose: DMatrix<f64>,
    gradient: DVector<f64>,
}
struct Normal {
    global: DMatrix<f64>,
    gradient: DVector<f64>,
    local: Vec<LocalNormal>,
}

type SchurNormal = (DMatrix<f64>, DVector<f64>, Vec<DMatrix<f64>>);

impl Normal {
    fn schur(&self, damping: f64) -> Result<SchurNormal> {
        let mut h = self.global.clone();
        let mut g = self.gradient.clone();
        let mut inverses = Vec::new();
        for n in 0..h.nrows() {
            h[(n, n)] += damping * (h[(n, n)] + 1e-9);
        }
        for l in &self.local {
            let mut pose = l.pose.clone();
            for n in 0..6 {
                pose[(n, n)] += damping * (pose[(n, n)] + 1e-9);
            }
            let inverse = pose.try_inverse().ok_or(CalibrationError::Degenerate)?;
            h -= &l.cross * &inverse * l.cross.transpose();
            g -= &l.cross * &inverse * &l.gradient;
            inverses.push(inverse);
        }
        Ok((h, g, inverses))
    }
    fn solve(&self, damping: f64) -> Result<(DVector<f64>, Vec<DVector<f64>>)> {
        let (h, g, inverses) = self.schur(damping)?;
        let global = h.lu().solve(&(-g)).ok_or(CalibrationError::Degenerate)?;
        let local = self
            .local
            .iter()
            .zip(inverses)
            .map(|(l, inv)| -inv * (&l.gradient + l.cross.transpose() * &global))
            .collect();
        if !global.iter().all(|v| v.is_finite()) {
            return Err(CalibrationError::NumericalFailure);
        }
        Ok((global, local))
    }
}

fn normal_equations(
    views: &[IntrinsicView],
    i: Intrinsics,
    poses: &[Extrinsics],
    n: usize,
    delta: f64,
) -> Result<Normal> {
    let mut normal = Normal {
        global: DMatrix::zeros(n, n),
        gradient: DVector::zeros(n),
        local: Vec::new(),
    };
    for (v, &p) in views.iter().zip(poses) {
        let mut r = residual(v, i, p)?;
        let mut jg = DMatrix::zeros(r.len(), n);
        let mut jp = DMatrix::zeros(r.len(), 6);
        for k in 0..n {
            let mut d = DVector::zeros(n);
            d[k] = 1e-6;
            jg.set_column(
                k,
                &((residual(v, increment_intrinsics(i, &d), p)?
                    - residual(v, increment_intrinsics(i, &(-d)), p)?)
                    / 2e-6),
            );
        }
        for k in 0..6 {
            let mut d = DVector::zeros(6);
            d[k] = 1e-6;
            jp.set_column(
                k,
                &((residual(v, i, increment_pose(p, &d))?
                    - residual(v, i, increment_pose(p, &(-d)))?)
                    / 2e-6),
            );
        }
        for k in 0..v.image_points.len() {
            let weight = (delta / r[2 * k].hypot(r[2 * k + 1]).max(delta)).sqrt();
            for row in [2 * k, 2 * k + 1] {
                r[row] *= weight;
                jg.row_mut(row).scale_mut(weight);
                jp.row_mut(row).scale_mut(weight);
            }
        }
        normal.global += jg.transpose() * &jg;
        normal.gradient += jg.transpose() * &r;
        normal.local.push(LocalNormal {
            cross: jg.transpose() * &jp,
            pose: jp.transpose() * &jp,
            gradient: jp.transpose() * r,
        });
    }
    Ok(normal)
}
