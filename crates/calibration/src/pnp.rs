use crate::{CalibrationError, Result, geometry};
use mocap_core::{CameraModel, Extrinsics, Intrinsics, Mat3, Point3, Quat, Vec3};
use nalgebra::{DMatrix, DVector, Matrix2, Matrix4, SMatrix, SVector, SymmetricEigen, Vector2};

/// Refined world-to-camera pose and distorted pixel residual lengths.
#[derive(Debug, Clone)]
pub struct PnpSolution {
    pub extrinsics: Extrinsics,
    pub residuals_px: Vec<f64>,
    pub iterations: usize,
}

/// Solve planar PnP (at least four points) or spatial DLT PnP (at least six).
pub fn solve_pnp(
    model_points: &[Point3],
    image_points: &[Vector2<f64>],
    intrinsics: &Intrinsics,
) -> Result<Extrinsics> {
    Ok(solve_pnp_with_residuals(model_points, image_points, intrinsics)?.extrinsics)
}

/// Homography/DLT initialization followed by damped reprojection refinement.
pub fn solve_pnp_with_residuals(
    points: &[Point3],
    pixels: &[Vector2<f64>],
    intrinsics: &Intrinsics,
) -> Result<PnpSolution> {
    check(points, pixels, intrinsics)?;
    let (center, basis, spread) = geometry::principal(points)?;
    let normalized: Vec<_> = pixels
        .iter()
        .map(|p| intrinsics.undistort_pixel(p.x, p.y))
        .collect();
    if !normalized.iter().all(|p| p.iter().all(|x| x.is_finite())) {
        return Err(CalibrationError::NumericalFailure);
    }
    let initial = if spread.z <= spread.x * 1e-10 {
        planar_initial(points, &normalized, center, basis, intrinsics, pixels)?
    } else {
        if points.len() < 6 {
            return Err(CalibrationError::InvalidInput(
                "spatial DLT requires six points",
            ));
        }
        spatial_initial(points, &normalized, center, intrinsics, pixels)?
    };
    refine_pose(points, pixels, intrinsics, initial)
}

fn check(points: &[Point3], pixels: &[Vector2<f64>], i: &Intrinsics) -> Result<()> {
    geometry::check_intrinsics(i)?;
    if points.len() != pixels.len()
        || points.len() < 4
        || !geometry::finite_points(points)
        || !pixels.iter().all(|p| p.iter().all(|v| v.is_finite()))
    {
        return Err(CalibrationError::InvalidInput("PnP correspondences"));
    }
    geometry::principal(points)?;
    let mean = pixels.iter().fold(Vector2::zeros(), |sum, p| sum + p) / pixels.len() as f64;
    let covariance = pixels.iter().fold(Matrix2::zeros(), |sum, p| {
        let v = p - mean;
        sum + v * v.transpose()
    }) / pixels.len() as f64;
    if !covariance.iter().all(|v| v.is_finite()) {
        return Err(CalibrationError::NumericalFailure);
    }
    let eigen = SymmetricEigen::new(covariance).eigenvalues;
    if eigen.max() < 1e-12 || eigen.min() <= eigen.max() * 1e-8 {
        return Err(CalibrationError::Degenerate);
    }
    Ok(())
}

fn null_vector(a: DMatrix<f64>) -> Result<DVector<f64>> {
    let gram = a.transpose() * a;
    if !gram.iter().all(|v| v.is_finite()) {
        return Err(CalibrationError::NumericalFailure);
    }
    let eigen = SymmetricEigen::new(gram);
    let mut order: Vec<_> = (0..eigen.eigenvalues.len()).collect();
    order.sort_by(|&a, &b| eigen.eigenvalues[a].total_cmp(&eigen.eigenvalues[b]));
    let largest = eigen.eigenvalues[*order.last().ok_or(CalibrationError::Degenerate)?];
    if !largest.is_finite() || eigen.eigenvalues[order[1]] <= largest * 1e-12 {
        return Err(CalibrationError::Degenerate);
    }
    Ok(eigen.eigenvectors.column(order[0]).into_owned())
}

fn normalize_2d(points: &[Vector2<f64>]) -> Result<(Vec<Vector2<f64>>, Mat3)> {
    let mean = points.iter().fold(Vector2::zeros(), |a, p| a + p) / points.len() as f64;
    let rms = (points
        .iter()
        .map(|p| (p - mean).norm_squared())
        .sum::<f64>()
        / points.len() as f64)
        .sqrt();
    if rms < 1e-12 || !rms.is_finite() {
        return Err(CalibrationError::Degenerate);
    }
    let s = 2.0_f64.sqrt() / rms;
    let t = Mat3::new(s, 0.0, -s * mean.x, 0.0, s, -s * mean.y, 0.0, 0.0, 1.0);
    Ok((points.iter().map(|p| (p - mean) * s).collect(), t))
}

fn planar_initial(
    points: &[Point3],
    pixels: &[Vector2<f64>],
    center: Vec3,
    basis: Mat3,
    intrinsics: &Intrinsics,
    distorted: &[Vector2<f64>],
) -> Result<Extrinsics> {
    let local: Vec<_> = points
        .iter()
        .map(|p| {
            let q = basis.transpose() * (p.coords - center);
            Vector2::new(q.x, q.y)
        })
        .collect();
    let (object, to) = normalize_2d(&local)?;
    let (image, ti) = normalize_2d(pixels)?;
    let mut a = DMatrix::zeros(points.len() * 2, 9);
    for (n, (p, q)) in object.iter().zip(&image).enumerate() {
        let rows = [
            [-p.x, -p.y, -1.0, 0.0, 0.0, 0.0, q.x * p.x, q.x * p.y, q.x],
            [0.0, 0.0, 0.0, -p.x, -p.y, -1.0, q.y * p.x, q.y * p.y, q.y],
        ];
        for r in 0..2 {
            for c in 0..9 {
                a[(n * 2 + r, c)] = rows[r][c];
            }
        }
    }
    let h = null_vector(a)?;
    let h = ti.try_inverse().ok_or(CalibrationError::NumericalFailure)?
        * Mat3::from_row_slice(h.as_slice())
        * to;
    let scale = 2.0 / (h.column(0).norm() + h.column(1).norm());
    let mut candidates = Vec::new();
    for sign in [-1.0, 1.0] {
        let x = h.column(0).into_owned() * scale * sign;
        let y = h.column(1).into_owned() * scale * sign;
        let local_r = geometry::nearest_rotation(Mat3::from_columns(&[x, y, x.cross(&y)]))?;
        let rotation =
            Quat::from_matrix(&(local_r.to_rotation_matrix().matrix() * basis.transpose()));
        let translation = h.column(2).into_owned() * scale * sign - rotation * center;
        candidates.push(Extrinsics {
            rotation,
            translation,
        });
    }
    select_candidate(candidates, points, distorted, intrinsics)
}

fn spatial_initial(
    points: &[Point3],
    pixels: &[Vector2<f64>],
    center: Vec3,
    intrinsics: &Intrinsics,
    distorted: &[Vector2<f64>],
) -> Result<Extrinsics> {
    let rms = (points
        .iter()
        .map(|p| (p.coords - center).norm_squared())
        .sum::<f64>()
        / points.len() as f64)
        .sqrt();
    let s = 3.0_f64.sqrt() / rms;
    let mut to = Matrix4::identity() * s;
    to[(3, 3)] = 1.0;
    to.fixed_view_mut::<3, 1>(0, 3).copy_from(&(-center * s));
    let (image, ti) = normalize_2d(pixels)?;
    let mut a = DMatrix::zeros(points.len() * 2, 12);
    for (n, (p, q)) in points.iter().zip(&image).enumerate() {
        let v = (p.coords - center) * s;
        let x = [v.x, v.y, v.z, 1.0];
        for c in 0..4 {
            a[(2 * n, c)] = -x[c];
            a[(2 * n, 8 + c)] = q.x * x[c];
            a[(2 * n + 1, 4 + c)] = -x[c];
            a[(2 * n + 1, 8 + c)] = q.y * x[c];
        }
    }
    let p = null_vector(a)?;
    let p = ti.try_inverse().ok_or(CalibrationError::NumericalFailure)?
        * SMatrix::<f64, 3, 4>::from_row_slice(p.as_slice())
        * to;
    let m = p.fixed_view::<3, 3>(0, 0).into_owned();
    let scale = 3.0 / m.svd(false, false).singular_values.sum();
    let candidates = [-1.0, 1.0]
        .into_iter()
        .map(|sign| {
            Ok(Extrinsics {
                rotation: geometry::nearest_rotation(m * scale * sign)?,
                translation: p.column(3).into_owned() * scale * sign,
            })
        })
        .collect::<Result<Vec<_>>>()?;
    select_candidate(candidates, points, distorted, intrinsics)
}

fn select_candidate(
    candidates: Vec<Extrinsics>,
    points: &[Point3],
    pixels: &[Vector2<f64>],
    intrinsics: &Intrinsics,
) -> Result<Extrinsics> {
    candidates
        .into_iter()
        .filter_map(|pose| {
            residual_vector(points, pixels, intrinsics, pose)
                .ok()
                .map(|r| (pose, r.norm_squared()))
        })
        .min_by(|a, b| a.1.total_cmp(&b.1))
        .map(|v| v.0)
        .ok_or(CalibrationError::NonPositiveDepth)
}

fn residual_vector(
    points: &[Point3],
    pixels: &[Vector2<f64>],
    intrinsics: &Intrinsics,
    pose: Extrinsics,
) -> Result<DVector<f64>> {
    let camera = CameraModel {
        intrinsics: *intrinsics,
        extrinsics: pose,
    };
    let mut residuals = DVector::zeros(points.len() * 2);
    for (n, (p, pixel)) in points.iter().zip(pixels).enumerate() {
        let r = camera
            .project(p)
            .ok_or(CalibrationError::NonPositiveDepth)?
            - pixel;
        if !r.iter().all(|v| v.is_finite()) {
            return Err(CalibrationError::NumericalFailure);
        }
        residuals[2 * n] = r.x;
        residuals[2 * n + 1] = r.y;
    }
    Ok(residuals)
}

fn increment(pose: Extrinsics, step: &SVector<f64, 6>) -> Extrinsics {
    Extrinsics {
        rotation: Quat::from_scaled_axis(step.fixed_rows::<3>(0).into_owned()) * pose.rotation,
        translation: pose.translation + step.fixed_rows::<3>(3),
    }
}

fn small_pose_correction(pose: Extrinsics, step: &DVector<f64>) -> bool {
    // Standard relative parameter tolerance for a double-precision nonlinear fit.
    // Rotation increments are in radians; translations scale with the current pose.
    let tolerance = f64::EPSILON.sqrt();
    step.fixed_rows::<3>(0).norm() <= tolerance
        && step.fixed_rows::<3>(3).norm() <= tolerance * (1.0 + pose.translation.norm())
}

/// Refine a supplied pose using known intrinsics and positive-depth correspondences.
pub fn refine_pose(
    points: &[Point3],
    pixels: &[Vector2<f64>],
    intrinsics: &Intrinsics,
    initial: Extrinsics,
) -> Result<PnpSolution> {
    check(points, pixels, intrinsics)?;
    let mut pose = initial;
    let mut residual = residual_vector(points, pixels, intrinsics, pose)?;
    let mut damping = 1e-3;
    let mut iterations = 0;
    for iteration in 0..150 {
        iterations = iteration + 1;
        let mut jacobian = DMatrix::zeros(residual.len(), 6);
        for axis in 0..6 {
            let mut delta = SVector::<f64, 6>::zeros();
            delta[axis] = 1e-6;
            let plus = residual_vector(points, pixels, intrinsics, increment(pose, &delta))?;
            let minus = residual_vector(points, pixels, intrinsics, increment(pose, &(-delta)))?;
            jacobian.set_column(axis, &((plus - minus) / 2e-6));
        }
        let mut h = jacobian.transpose() * &jacobian;
        let gradient = jacobian.transpose() * &residual;
        let correction = h
            .clone()
            .lu()
            .solve(&(-&gradient))
            .ok_or(CalibrationError::NumericalFailure)?;
        if !correction.iter().all(|v| v.is_finite()) {
            return Err(CalibrationError::NumericalFailure);
        }
        // Test the undamped correction before requiring a strict cost decrease:
        // near a noisy optimum, projection roundoff can mask the remaining decrease.
        // A damped step alone is unsafe: large damping makes any step look small.
        let predicted_decrease = -gradient.dot(&correction);
        // Subtracting source pixels from projected pixels sets the cost precision.
        // Allow a small arithmetic margin, plus the squared-residual sum's error.
        let cost_roundoff = 16.0
            * f64::EPSILON
            * residual
                .iter()
                .zip(pixels.iter().flat_map(|p| p.iter()))
                .map(|(r, p)| r.abs() * (p.abs() + (p + r).abs()))
                .sum::<f64>()
            + residual.len() as f64 * f64::EPSILON * residual.norm_squared();
        if small_pose_correction(pose, &correction)
            && predicted_decrease >= 0.0
            && predicted_decrease <= cost_roundoff
        {
            break;
        }
        for i in 0..6 {
            h[(i, i)] += damping * (h[(i, i)] + 1e-9);
        }
        let step = h
            .lu()
            .solve(&(-&gradient))
            .ok_or(CalibrationError::NumericalFailure)?;
        if !step.iter().all(|v| v.is_finite()) {
            return Err(CalibrationError::NumericalFailure);
        }
        let step = SVector::<f64, 6>::from_column_slice(step.as_slice());
        let candidate = increment(pose, &step);
        if let Ok(new_residual) = residual_vector(points, pixels, intrinsics, candidate)
            && new_residual.norm_squared() < residual.norm_squared()
        {
            pose = candidate;
            residual = new_residual;
            damping = (damping / 3.0).max(1e-12);
        } else {
            damping *= 10.0;
            if damping > 1e15 {
                return Err(CalibrationError::NumericalFailure);
            }
        }
        if iteration == 149 {
            return Err(CalibrationError::NumericalFailure);
        }
    }
    Ok(PnpSolution {
        extrinsics: pose,
        residuals_px: residual
            .as_slice()
            .chunks_exact(2)
            .map(|r| r[0].hypot(r[1]))
            .collect(),
        iterations,
    })
}

#[cfg(test)]
mod tests;

/// Residual lengths; refuses non-positive depths and invalid numeric inputs.
pub fn reprojection_residuals(
    points: &[Point3],
    pixels: &[Vector2<f64>],
    intrinsics: &Intrinsics,
    extrinsics: Extrinsics,
) -> Result<Vec<f64>> {
    geometry::check_intrinsics(intrinsics)?;
    if points.len() != pixels.len()
        || points.is_empty()
        || !geometry::finite_points(points)
        || !pixels.iter().all(|p| p.iter().all(|v| v.is_finite()))
    {
        return Err(CalibrationError::InvalidInput(
            "reprojection correspondences",
        ));
    }
    Ok(residual_vector(points, pixels, intrinsics, extrinsics)?
        .as_slice()
        .chunks_exact(2)
        .map(|r| r[0].hypot(r[1]))
        .collect())
}
