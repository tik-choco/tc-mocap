use crate::{CalibrationError, Result};
use mocap_core::{Intrinsics, Mat3, Point3, Quat, Vec3};
use nalgebra::SymmetricEigen;

pub(crate) fn check_intrinsics(i: &Intrinsics) -> Result<()> {
    let d = i.distortion;
    if i.size.width == 0
        || i.size.height == 0
        || i.fx <= 0.0
        || i.fy <= 0.0
        || ![i.fx, i.fy, i.cx, i.cy, d.k1, d.k2, d.p1, d.p2, d.k3]
            .iter()
            .all(|x| x.is_finite())
    {
        return Err(CalibrationError::InvalidInput("intrinsics"));
    }
    Ok(())
}

pub(crate) fn finite_points(points: &[Point3]) -> bool {
    points
        .iter()
        .all(|p| p.coords.iter().all(|v| v.is_finite()))
}

/// Principal directions ordered by decreasing spread.
pub(crate) fn principal(points: &[Point3]) -> Result<(Vec3, Mat3, Vec3)> {
    if points.len() < 3 || !finite_points(points) {
        return Err(CalibrationError::InvalidInput("3D points"));
    }
    let center = points.iter().fold(Vec3::zeros(), |a, p| a + p.coords) / points.len() as f64;
    let covariance = points.iter().fold(Mat3::zeros(), |a, p| {
        let v = p.coords - center;
        a + v * v.transpose()
    }) / points.len() as f64;
    if !center
        .iter()
        .chain(covariance.iter())
        .all(|v| v.is_finite())
    {
        return Err(CalibrationError::NumericalFailure);
    }
    let eigen = SymmetricEigen::new(covariance);
    let mut order = [0, 1, 2];
    order.sort_by(|&a, &b| eigen.eigenvalues[b].total_cmp(&eigen.eigenvalues[a]));
    let spread = Vec3::new(
        eigen.eigenvalues[order[0]],
        eigen.eigenvalues[order[1]],
        eigen.eigenvalues[order[2]],
    );
    if !spread.iter().all(|v| v.is_finite()) || spread.x <= 1e-14 || spread.y <= spread.x * 1e-8 {
        return Err(CalibrationError::Degenerate);
    }
    let x = eigen.eigenvectors.column(order[0]).into_owned();
    let y = eigen.eigenvectors.column(order[1]).into_owned();
    Ok((center, Mat3::from_columns(&[x, y, x.cross(&y)]), spread))
}

pub(crate) fn nearest_rotation(m: Mat3) -> Result<Quat> {
    if !m.iter().all(|v| v.is_finite()) {
        return Err(CalibrationError::NumericalFailure);
    }
    let svd = m.svd(true, true);
    let u = svd.u.ok_or(CalibrationError::NumericalFailure)?;
    let vt = svd.v_t.ok_or(CalibrationError::NumericalFailure)?;
    let mut correction = Mat3::identity();
    correction[(2, 2)] = (u * vt).determinant().signum();
    Ok(Quat::from_matrix(&(u * correction * vt)))
}

pub(crate) fn percentile(values: &[f64], q: f64) -> f64 {
    if values.is_empty() {
        return f64::INFINITY;
    }
    let mut sorted = values.to_vec();
    sorted.sort_by(f64::total_cmp);
    let index = q * (sorted.len() - 1) as f64;
    let low = index.floor() as usize;
    let high = index.ceil() as usize;
    sorted[low] + (sorted[high] - sorted[low]) * index.fract()
}
