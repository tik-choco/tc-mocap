//! Allocation-free block Gauss-Newton fit of a wrist-anchored articulated hand.

use super::{Palm, PointViews, RATIOS};
use mocap_core::{HAND_POINT_COUNT, Mat3, Point3, Quat, Vec3};
use nalgebra::{SMatrix, SVector, Vector2};

#[derive(Clone)]
pub(super) struct Fit {
    pub rotation: Quat,
    pub angles: [[f64; 4]; 5],
    pub lengths: [f64; HAND_POINT_COUNT],
    pub initialized: bool,
}

impl Default for Fit {
    fn default() -> Self {
        Self {
            rotation: Quat::identity(),
            angles: [[0.0, 0.2, 0.35, 0.245]; 5],
            lengths: [0.0; HAND_POINT_COUNT],
            initialized: false,
        }
    }
}

impl Fit {
    pub fn initialize(&mut self, palm: Palm, forearm: f64, side: usize) {
        let y = palm.distal;
        let x = y.cross(&palm.normal).normalize();
        let z = x.cross(&y).normalize();
        self.rotation = Quat::from_matrix(&Mat3::from_columns(&[x, y, z]));
        self.lengths = RATIOS.map(|ratio| ratio * forearm);
        self.angles[0][0] = if side == 0 { -0.65 } else { 0.65 };
        self.initialized = true;
    }

    pub fn points(&self, side: usize) -> [Vec3; HAND_POINT_COUNT] {
        let mut points = [Vec3::zeros(); HAND_POINT_COUNT];
        for finger in 0..5 {
            let chain = self.finger(side, finger, self.angles[finger]);
            points[1 + 4 * finger..5 + 4 * finger].copy_from_slice(&chain);
        }
        points
    }

    fn finger(&self, side: usize, finger: usize, angles: [f64; 4]) -> [Vec3; 4] {
        let sign = if side == 0 { -1.0 } else { 1.0 };
        // Generic palm shape; root distances and phalanges learn slowly from
        // well-conditioned multiview evidence. No synthetic truth is imported.
        let lateral = [0.115, 0.09, 0.015, -0.065, -0.13][finger] * sign;
        let distal = [0.095, 0.28, 0.30, 0.285, 0.245][finger];
        let base = 1 + finger * 4;
        let mut local = Vec3::new(lateral, distal, 0.0).normalize() * self.lengths[base];
        let mut points = [self.rotation * local; 4];
        let (spread_sin, spread_cos) = angles[0].sin_cos();
        let mut flex = 0.0;
        for link in 0..3 {
            flex += angles[link + 1];
            let (sin, cos) = flex.sin_cos();
            local +=
                Vec3::new(spread_sin * cos, spread_cos * cos, sin) * self.lengths[base + link + 1];
            points[link + 1] = self.rotation * local;
        }
        points
    }

    /// Three alternating small systems, warm-started once per observation set.
    pub fn solve(
        &mut self,
        views: &PointViews,
        origin: Vec3,
        side: usize,
        active: [bool; 5],
        elapsed_s: f64,
    ) {
        let previous = self.clone();
        let temporal = (0.35 / elapsed_s.max(0.016)).clamp(0.15, 16.0);
        for _ in 0..3 {
            self.solve_palm(views, origin, side, &previous, temporal);
            for (finger, enabled) in active.iter().enumerate() {
                if *enabled {
                    self.solve_finger(views, origin, side, finger, &previous, temporal);
                }
            }
        }
    }

    fn solve_palm(
        &mut self,
        views: &PointViews,
        origin: Vec3,
        side: usize,
        previous: &Self,
        temporal: f64,
    ) {
        let points = self.points(side);
        let mut h = SMatrix::<f64, 3, 3>::identity() * temporal;
        let mut g = (self.rotation * previous.rotation.inverse()).scaled_axis() * temporal;
        let mut old_cost = temporal * self.rotation.angle_to(&previous.rotation).powi(2);
        // Distal evidence also constrains the palm when roots are occluded.
        for point in 1..HAND_POINT_COUNT {
            let p = points[point];
            let derivative = [
                Vec3::x().cross(&p),
                Vec3::y().cross(&p),
                Vec3::z().cross(&p),
            ];
            accumulate(
                &views[point],
                p + origin,
                derivative,
                &mut h,
                &mut g,
                &mut old_cost,
            );
        }
        h += SMatrix::<f64, 3, 3>::identity() * 0.1;
        let Some(mut step) = h.cholesky().map(|c| c.solve(&-g)) else {
            return;
        };
        if !step.iter().all(|x| x.is_finite()) {
            return;
        }
        let norm = step.norm();
        if norm > 0.25 {
            step *= 0.25 / norm;
        }
        let old = self.rotation;
        for fraction in [1.0, 0.5] {
            self.rotation = Quat::from_scaled_axis(step * fraction) * old;
            let candidate = self.points(side);
            let cost = temporal * self.rotation.angle_to(&previous.rotation).powi(2)
                + (1..HAND_POINT_COUNT)
                    .map(|point| reprojection_cost(&views[point], candidate[point] + origin))
                    .sum::<f64>();
            if cost <= old_cost {
                return;
            }
        }
        self.rotation = old;
    }

    fn solve_finger(
        &mut self,
        views: &PointViews,
        origin: Vec3,
        side: usize,
        finger: usize,
        previous: &Self,
        temporal: f64,
    ) {
        let angles = self.angles[finger];
        let points = self.finger(side, finger, angles);
        let mut derivatives = [[Vec3::zeros(); 4]; 4];
        let base = 1 + finger * 4;
        let (spread_sin, spread_cos) = angles[0].sin_cos();
        let mut flex = 0.0;
        for link in 1..4 {
            flex += angles[link];
            let (sin, cos) = flex.sin_cos();
            let length = self.lengths[base + link];
            let spread =
                self.rotation * Vec3::new(spread_cos * cos, -spread_sin * cos, 0.0) * length;
            derivatives[0][link] = derivatives[0][link - 1] + spread;
            let bend =
                self.rotation * Vec3::new(-spread_sin * sin, -spread_cos * sin, cos) * length;
            for (parameter, derivative) in derivatives.iter_mut().enumerate().skip(1) {
                derivative[link] = derivative[link - 1]
                    + if parameter <= link {
                        bend
                    } else {
                        Vec3::zeros()
                    };
            }
        }
        let evidence: f64 = views[base + 1..base + 4]
            .iter()
            .flatten()
            .flatten()
            .map(|v| v.evidence_weight())
            .sum();
        let prior_weight = 0.4 / (1.0 + evidence);
        let mut h = SMatrix::<f64, 4, 4>::zeros();
        let mut g = SVector::<f64, 4>::zeros();
        let mut old_cost = 0.0;
        for i in 1..4 {
            accumulate(
                &views[base + i],
                origin + points[i],
                std::array::from_fn(|j| derivatives[j][i]),
                &mut h,
                &mut g,
                &mut old_cost,
            );
        }
        let reference = previous.angles[finger];
        let rest = [
            if finger == 0 {
                if side == 0 { -0.65 } else { 0.65 }
            } else {
                0.0
            },
            0.2,
            0.35,
            0.245,
        ];
        for i in 0..4 {
            h[(i, i)] += temporal + prior_weight + 0.05;
            g[i] += temporal * (angles[i] - reference[i]) + prior_weight * (angles[i] - rest[i]);
            let (lo, hi) = limits(finger, i, side);
            // Soft barrier in a narrow band, plus hard projected limits below.
            let margin = 0.08;
            let violation = if angles[i] < lo + margin {
                angles[i] - lo - margin
            } else if angles[i] > hi - margin {
                angles[i] - hi + margin
            } else {
                0.0
            };
            if violation != 0.0 {
                h[(i, i)] += 0.3;
                g[i] += 0.3 * violation;
            }
        }
        // DIP/PIP coupling remains soft so visible unusual articulation wins.
        if finger > 0 {
            let j = SVector::<f64, 4>::new(0.0, 0.0, -0.7, 1.0);
            h += j * j.transpose() * 16.0;
            g += j * (angles[3] - 0.7 * angles[2]) * 16.0;
        }
        let Some(mut step) = h.cholesky().map(|c| c.solve(&-g)) else {
            return;
        };
        if !step.iter().all(|x| x.is_finite()) {
            return;
        }
        let largest = step.amax();
        if largest > 0.35 {
            step *= 0.35 / largest;
        }
        let penalty = |a: [f64; 4]| {
            let mut cost = 0.0;
            for i in 0..4 {
                cost += temporal * (a[i] - reference[i]).powi(2)
                    + prior_weight * (a[i] - rest[i]).powi(2);
                let (lo, hi) = limits(finger, i, side);
                cost += 0.3
                    * ((lo + 0.08 - a[i]).max(0.0).powi(2) + (a[i] - hi + 0.08).max(0.0).powi(2));
            }
            if finger > 0 {
                cost += 16.0 * (a[3] - 0.7 * a[2]).powi(2);
            }
            cost
        };
        old_cost += penalty(angles);
        for fraction in [1.0, 0.5] {
            let candidate = std::array::from_fn(|i| {
                let (lo, hi) = limits(finger, i, side);
                (angles[i] + step[i] * fraction).clamp(lo, hi)
            });
            let points = self.finger(side, finger, candidate);
            let cost = (1..4)
                .map(|i| reprojection_cost(&views[base + i], origin + points[i]))
                .sum::<f64>()
                + penalty(candidate);
            if cost <= old_cost {
                self.angles[finger] = candidate;
                return;
            }
        }
    }
}

fn limits(finger: usize, parameter: usize, side: usize) -> (f64, f64) {
    match parameter {
        0 if finger == 0 => {
            if side == 0 {
                (-1.5, 0.25)
            } else {
                (-0.25, 1.5)
            }
        }
        0 => (-0.45, 0.45),
        1 => (-0.2, 1.75),
        2 => (0.0, 2.1),
        _ => (0.0, 1.6),
    }
}

// Analytic Brown-Conrady projection derivative; preserves the camera contract.
fn projection(
    view: &super::geometry::View,
    point: Vec3,
) -> Option<(Vector2<f64>, SMatrix<f64, 2, 3>)> {
    let camera = &view.camera;
    let p = camera.extrinsics.world_to_camera(&Point3::from(point));
    if p.z <= 1e-6 {
        return None;
    }
    let x = p.x / p.z;
    let y = p.y / p.z;
    let i = &camera.intrinsics;
    let d = &i.distortion;
    let r2 = x * x + y * y;
    let radial = 1.0 + d.k1 * r2 + d.k2 * r2 * r2 + d.k3 * r2 * r2 * r2;
    let slope = d.k1 + 2.0 * d.k2 * r2 + 3.0 * d.k3 * r2 * r2;
    let a = radial + 2.0 * x * x * slope + 2.0 * d.p1 * y + 6.0 * d.p2 * x;
    let b = 2.0 * x * y * slope + 2.0 * d.p1 * x + 2.0 * d.p2 * y;
    let c = radial + 2.0 * y * y * slope + 6.0 * d.p1 * y + 2.0 * d.p2 * x;
    let distorted = SMatrix::<f64, 2, 2>::new(i.fx * a, i.fx * b, i.fy * b, i.fy * c);
    let perspective = SMatrix::<f64, 2, 3>::new(1.0 / p.z, 0.0, -x / p.z, 0.0, 1.0 / p.z, -y / p.z);
    Some((
        i.distort_normalized(x, y),
        distorted * perspective * camera.extrinsics.rotation.to_rotation_matrix().matrix(),
    ))
}

const HUBER_PX: f64 = 3.0;
fn huber(norm: f64) -> f64 {
    if norm <= HUBER_PX {
        norm * norm
    } else {
        2.0 * HUBER_PX * norm - HUBER_PX * HUBER_PX
    }
}
fn reprojection_cost(views: &[Option<super::geometry::View>; 4], point: Vec3) -> f64 {
    views
        .iter()
        .flatten()
        .map(|v| v.evidence_weight() * huber(super::geometry::residual(v, point)))
        .sum()
}
fn accumulate<const N: usize>(
    views: &[Option<super::geometry::View>; 4],
    point: Vec3,
    derivatives: [Vec3; N],
    h: &mut SMatrix<f64, N, N>,
    g: &mut SVector<f64, N>,
    cost: &mut f64,
) {
    for v in views.iter().flatten() {
        let Some((pixel, project)) = projection(v, point) else {
            continue;
        };
        let residual = pixel - v.estimate.pixel;
        let norm = residual.norm();
        *cost += v.evidence_weight() * huber(norm);
        let weight = v.evidence_weight() * (HUBER_PX / norm.max(1e-9)).min(1.0);
        let jacobian =
            SMatrix::<f64, 2, N>::from_fn(|r, c| project.row(r).dot(&derivatives[c].transpose()));
        *h += jacobian.transpose() * jacobian * weight;
        *g += jacobian.transpose() * residual * weight;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{JointEstimate2D, geometry::View};
    use mocap_core::{CameraModel, Distortion, Extrinsics, HostTime, ImageSize, Intrinsics};

    fn view(point: Vec3) -> View {
        let camera = CameraModel {
            intrinsics: Intrinsics {
                size: ImageSize {
                    width: 1280,
                    height: 720,
                },
                fx: 900.0,
                fy: 920.0,
                cx: 640.0,
                cy: 360.0,
                distortion: Distortion {
                    k1: -0.1,
                    k2: 0.02,
                    k3: -0.003,
                    p1: 0.001,
                    p2: -0.002,
                },
                revision: 1,
            },
            extrinsics: Extrinsics {
                rotation: Quat::from_euler_angles(0.1, -0.15, 0.05),
                translation: Vec3::new(0.2, -0.1, 2.0),
            },
        };
        View::new(
            camera,
            JointEstimate2D {
                pixel: camera.project(&Point3::from(point)).expect("visible"),
                score: 0.9,
                observation_time: HostTime(0),
                time_uncertainty_s: 0.0,
                interpolated: false,
            },
            1.0,
        )
    }

    #[test]
    fn distorted_projection_derivative_matches_central_difference() {
        let point = Vec3::new(0.5, 0.7, 0.3);
        let view = view(point);
        let (pixel, derivative) = projection(&view, point).expect("projection");
        assert!((pixel - view.estimate.pixel).norm() < 1e-10);
        for axis in 0..3 {
            let mut delta = Vec3::zeros();
            delta[axis] = 1e-5;
            let plus = view
                .camera
                .project(&Point3::from(point + delta))
                .expect("plus");
            let minus = view
                .camera
                .project(&Point3::from(point - delta))
                .expect("minus");
            assert!((derivative.column(axis) - (plus - minus) / 2e-5).norm() < 1e-5);
        }
    }

    #[test]
    fn noisy_articulation_stays_finite_and_preserves_every_link() {
        for side in 0..2 {
            let mut fit = Fit::default();
            fit.initialize(
                Palm {
                    distal: Vec3::y(),
                    normal: Vec3::z(),
                },
                0.26,
                side,
            );
            for finger in 0..5 {
                fit.angles[finger][1..].copy_from_slice(&[0.7, 1.0, 0.6]);
            }
            let truth = fit.points(side);
            let views: PointViews = std::array::from_fn(|point| {
                let mut v = view(truth[point]);
                v.estimate.pixel += Vector2::new(
                    ((point * 13) % 7) as f64 - 3.0,
                    ((point * 11) % 7) as f64 - 3.0,
                );
                [Some(v), None, None, None]
            });
            fit.angles = [[0.0, 0.2, 0.3, 0.2]; 5];
            for _ in 0..20 {
                fit.solve(&views, Vec3::zeros(), side, [true; 5], 1.0 / 30.0);
            }
            let points = fit.points(side);
            for (finger, angles) in fit.angles.iter().enumerate() {
                for (parameter, angle) in angles.iter().enumerate() {
                    let (lo, hi) = limits(finger, parameter, side);
                    assert!((lo..=hi).contains(angle));
                }
                let root = 1 + finger * 4;
                for point in root + 1..root + 4 {
                    assert!(
                        ((points[point] - points[point - 1]).norm() - fit.lengths[point]).abs()
                            < 1e-10
                    );
                }
            }
        }
    }
}
