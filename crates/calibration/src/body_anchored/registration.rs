//! Register one camera against an existing, unchanged metric body world.
//!
//! The caller supplies time-matched fused joints which exclude the new camera.
//! Unknown lenses use square pixels, a centred principal point and zero distortion.

use super::*;
use mocap_core::{Distortion, Extrinsics, Quat};
use nalgebra::{DMatrix, DVector};

/// A time-matched correspondence from installed cameras, never the target camera.
#[derive(Debug, Clone, Copy)]
pub struct RegistrationJoint {
    pub joint: Joint,
    pub world: Point3,
    pub u: f64,
    pub v: f64,
    /// Only permitted when exactly one installed camera supplies the reference.
    pub monocular: bool,
}

/// Camera poses are sensitive. Persist only after `passed`, without logging them.
#[derive(Debug, Clone)]
pub struct RegistrationReport {
    pub camera: Option<BodyCameraCalibration>,
    pub passed: bool,
    pub monocular_reference: bool,
    pub failed_gates: Vec<BodyAnchoredGate>,
}

struct RegistrationFrame {
    time: f64,
    joints: Vec<RegistrationJoint>,
}

/// Bounded, in-memory collection for a new camera in an established world.
pub struct FusedCameraRegistration {
    camera: CameraKey,
    size: ImageSize,
    known: Option<Intrinsics>,
    installed: usize,
    frames: Vec<RegistrationFrame>,
}

impl FusedCameraRegistration {
    /// Register a target lens and the number of independent installed cameras.
    pub fn new(
        camera: CameraKey,
        width: u32,
        height: u32,
        known: Option<KnownIntrinsics>,
        installed_camera_count: usize,
    ) -> Result<Self, BodyAnchoredError> {
        let size = ImageSize { width, height };
        if !(1..=3).contains(&installed_camera_count)
            || width == 0
            || height == 0
            || width > 16384
            || height > 16384
            || known
                .is_some_and(|i| i.size != size || crate::geometry::check_intrinsics(&i).is_err())
        {
            return Err(BodyAnchoredError::InvalidConfig);
        }
        Ok(Self {
            camera,
            size,
            known,
            installed: installed_camera_count,
            frames: Vec::new(),
        })
    }

    /// Samples already match the target timestamp; no nearest-frame reuse occurs here.
    pub fn push(
        &mut self,
        time: HostTime,
        joints: &[RegistrationJoint],
    ) -> Result<(), BodyAnchoredError> {
        if time.0 < 0 || joints.len() > JOINTS {
            return Err(BodyAnchoredError::InvalidSample);
        }
        let time = time.as_secs_f64();
        if self.frames.last().is_some_and(|f| time <= f.time) {
            return Err(BodyAnchoredError::NonMonotonicTime);
        }
        if self.frames.len() >= MAX_FRAMES
            || self.frames.first().is_some_and(|f| time - f.time > 120.0)
        {
            return Err(BodyAnchoredError::Capacity);
        }
        let mut seen = [false; JOINTS];
        for j in joints {
            if seen[j.joint.index()]
                || !j.world.coords.iter().all(|v| v.is_finite())
                || ![j.u, j.v].iter().all(|v| v.is_finite())
                || j.u < 0.0
                || j.v < 0.0
                || j.u >= self.size.width as f64
                || j.v >= self.size.height as f64
                || (j.monocular && self.installed != 1)
            {
                return Err(BodyAnchoredError::InvalidSample);
            }
            seen[j.joint.index()] = true;
        }
        self.frames.push(RegistrationFrame {
            time,
            joints: joints.to_vec(),
        });
        Ok(())
    }

    /// Coordinate-free collection advice; Ready does not imply acceptance.
    pub fn progress(&self) -> BodyAnchoredProgress {
        let (coverage, motion) =
            coverage_motion(&self.frames.iter().collect::<Vec<_>>(), self.size);
        let usable = self.frames.iter().filter(|f| f.joints.len() >= 6).count();
        BodyAnchoredProgress {
            camera: self.camera,
            frames: self.frames.len(),
            usable_frames: usable,
            duration_s: self
                .frames
                .first()
                .zip(self.frames.last())
                .map_or(0.0, |(a, b)| b.time - a.time),
            coverage_percent: coverage * 100.0,
            motion_fraction: motion,
            pair_overlap: vec![],
            hint: if usable < 24 {
                BodyAnchoredHint::CollectMore
            } else if coverage < 0.08 {
                BodyAnchoredHint::WalkInFullView
            } else if motion < 0.025 {
                BodyAnchoredHint::SwingArms
            } else {
                BodyAnchoredHint::Ready
            },
        }
    }

    /// Fit the first 70% of clock time; validate later frames without refitting.
    pub fn solve(&self) -> RegistrationReport {
        let mut r = RegistrationReport {
            camera: None,
            passed: false,
            monocular_reference: self
                .frames
                .iter()
                .any(|f| f.joints.iter().any(|j| j.monocular)),
            failed_gates: vec![],
        };
        let Some((first, last)) = self.frames.first().zip(self.frames.last()) else {
            r.failed_gates.push(BodyAnchoredGate::TooFewSharedFrames);
            return r;
        };
        let split = first.time + (last.time - first.time) * 0.7;
        let train: Vec<_> = self
            .frames
            .iter()
            .filter(|f| f.time <= split - GUARD)
            .collect();
        let holdout: Vec<_> = self
            .frames
            .iter()
            .filter(|f| f.time >= split + GUARD)
            .collect();
        if train.iter().filter(|f| f.joints.len() >= 6).count() < 24
            || holdout.iter().filter(|f| f.joints.len() >= 6).count() < 8
        {
            r.failed_gates.push(BodyAnchoredGate::TooFewSharedFrames);
            return r;
        }
        let (coverage, motion) = coverage_motion(&train, self.size);
        if coverage < 0.08 {
            r.failed_gates.push(BodyAnchoredGate::InsufficientCoverage);
        }
        if motion < 0.025 {
            r.failed_gates.push(BodyAnchoredGate::InsufficientMotion);
        }
        if !r.failed_gates.is_empty() {
            return r;
        }
        let all: Vec<_> = train
            .iter()
            .flat_map(|f| f.joints.iter().copied())
            .collect();
        // At most 256 fit correspondences, spread over the complete training interval.
        let fit: Vec<_> = (0..all.len().min(256))
            .map(|i| all[i * all.len() / all.len().min(256)])
            .collect();
        let candidates: Vec<_> = self.known.map_or_else(
            || {
                [0.5, 0.75, 1.0, 1.5, 2.0]
                    .map(|f| Intrinsics {
                        size: self.size,
                        fx: f * self.size.width as f64,
                        fy: f * self.size.width as f64,
                        cx: (self.size.width as f64 - 1.0) * 0.5,
                        cy: (self.size.height as f64 - 1.0) * 0.5,
                        distortion: Distortion::default(),
                        revision: 1,
                    })
                    .to_vec()
            },
            |i| vec![i],
        );
        let Some(initial) = candidates
            .into_iter()
            .filter_map(|i| seed(&fit, i))
            .min_by(|a, b| score(*a, &fit).total_cmp(&score(*b, &fit)))
        else {
            r.failed_gates.push(BodyAnchoredGate::DegenerateGeometry);
            return r;
        };
        let Some((model, focal_std)) = refine(&fit, initial, self.known.is_none()) else {
            r.failed_gates.push(BodyAnchoredGate::OptimizerNotConverged);
            return r;
        };
        if self.known.is_none()
            && (!focal_std.is_some_and(|s| s.is_finite() && s <= 0.15)
                || model.intrinsics.fx / self.size.width as f64 <= 0.4
                || model.intrinsics.fx / self.size.width as f64 >= 2.5)
        {
            r.failed_gates.push(BodyAnchoredGate::UnstableFocal);
        }
        let training = statistics(&train, model);
        let validation = statistics(&holdout, model);
        for stats in [&training, &validation] {
            if (stats.samples < 60
                || stats.frames < 8
                || stats.failed * 10 > stats.samples
                || stats.median_px > 6.0
                || stats.p95_px > 18.0
                || ![stats.median_px, stats.p95_px, stats.rms_px]
                    .iter()
                    .all(|v| v.is_finite()))
                && !r.failed_gates.contains(&BodyAnchoredGate::ResidualTooHigh)
            {
                r.failed_gates.push(BodyAnchoredGate::ResidualTooHigh);
            }
        }
        r.camera = Some(BodyCameraCalibration {
            camera: self.camera,
            model,
            world_from_camera: Pose3 {
                position: model.extrinsics.center().coords,
                rotation: model.extrinsics.rotation.inverse(),
            },
            lag_s: 0.0,
            training,
            holdout: validation,
            focal_relative_std: focal_std,
        });
        r.passed = r.failed_gates.is_empty();
        r
    }
}

fn coverage_motion(frames: &[&RegistrationFrame], size: ImageSize) -> (f64, f64) {
    let mut min = Vector2::repeat(f64::INFINITY);
    let mut max = Vector2::repeat(f64::NEG_INFINITY);
    let mut traces: [Vec<Vector2<f64>>; JOINTS] = std::array::from_fn(|_| vec![]);
    for j in frames.iter().flat_map(|f| &f.joints) {
        let p = Vector2::new(j.u, j.v);
        min = min.inf(&p);
        max = max.sup(&p);
        traces[j.joint.index()].push(p);
    }
    let coverage = if min.x.is_finite() {
        ((max.x - min.x) * (max.y - min.y) / (size.width as f64 * size.height as f64))
            .clamp(0.0, 1.0)
    } else {
        0.0
    };
    let motion = traces
        .iter()
        .filter(|t| t.len() > 3)
        .map(|t| {
            let mean = t.iter().copied().sum::<Vector2<f64>>() / t.len() as f64;
            (t.iter().map(|p| (p - mean).norm_squared()).sum::<f64>() / t.len() as f64).sqrt()
                / size.width as f64
        })
        .fold(0.0_f64, f64::max);
    (coverage, motion)
}
fn error(m: CameraModel, j: &RegistrationJoint) -> f64 {
    m.project(&j.world).map_or(1e6, |p| {
        (p - Vector2::new(j.u, j.v)).norm() * 720.0 / m.intrinsics.size.height as f64
    })
}
fn score(m: CameraModel, j: &[RegistrationJoint]) -> f64 {
    j.iter()
        .map(|j| error(m, j).min(18.0).powi(2) * if j.monocular { 0.25 } else { 1.0 })
        .sum::<f64>()
        / j.len() as f64
}

fn seed(joints: &[RegistrationJoint], intrinsics: Intrinsics) -> Option<CameraModel> {
    let mut best = None;
    let mut state = 0x9e3779b97f4a7c15u64;
    for round in 0..20 {
        let chosen: Vec<_> = if round == 0 {
            joints.iter().collect()
        } else {
            let mut ids = Vec::new();
            while ids.len() < 8 {
                state ^= state << 13;
                state ^= state >> 7;
                state ^= state << 17;
                let id = state as usize % joints.len();
                if !ids.contains(&id) {
                    ids.push(id);
                }
            }
            ids.into_iter().map(|i| &joints[i]).collect()
        };
        let points: Vec<_> = chosen.iter().map(|j| j.world).collect();
        let pixels: Vec<_> = chosen.iter().map(|j| Vector2::new(j.u, j.v)).collect();
        if let Ok(extrinsics) = crate::pnp::solve_pnp(&points, &pixels, &intrinsics) {
            let model = CameraModel {
                intrinsics,
                extrinsics,
            };
            let cost = score(model, joints);
            if best.as_ref().is_none_or(|(_, s)| cost < *s) {
                best = Some((model, cost));
            }
        }
    }
    best.map(|x| x.0)
}

fn increment(mut m: CameraModel, step: &DVector<f64>, unknown: bool) -> CameraModel {
    m.extrinsics = Extrinsics {
        rotation: Quat::from_scaled_axis(Vec3::new(step[0], step[1], step[2]))
            * m.extrinsics.rotation,
        translation: m.extrinsics.translation + Vec3::new(step[3], step[4], step[5]),
    };
    if unknown {
        m.intrinsics.fx *= step[6].exp();
        m.intrinsics.fy = m.intrinsics.fx;
    }
    m
}
fn residuals(joints: &[RegistrationJoint], m: CameraModel) -> Option<DVector<f64>> {
    let mut r = DVector::zeros(joints.len() * 2);
    let scale = 720.0 / m.intrinsics.size.height as f64;
    for (i, j) in joints.iter().enumerate() {
        let p = m.project(&j.world)? - Vector2::new(j.u, j.v);
        r[2 * i] = p.x * scale;
        r[2 * i + 1] = p.y * scale;
    }
    r.iter().all(|v| v.is_finite()).then_some(r)
}
fn robust_cost(joints: &[RegistrationJoint], r: &DVector<f64>) -> f64 {
    joints
        .iter()
        .enumerate()
        .map(|(i, j)| {
            let norm = r[2 * i].hypot(r[2 * i + 1]);
            let w = if j.monocular { 0.25 } else { 1.0 };
            w * if norm <= 6.0 {
                0.5 * norm * norm
            } else {
                6.0 * (norm - 3.0)
            }
        })
        .sum()
}
fn normal(
    joints: &[RegistrationJoint],
    m: CameraModel,
    unknown: bool,
) -> Option<(DMatrix<f64>, DVector<f64>, f64)> {
    let n = if unknown { 7 } else { 6 };
    let r = residuals(joints, m)?;
    let mut jac = DMatrix::zeros(r.len(), n);
    for a in 0..n {
        let mut d = DVector::zeros(n);
        d[a] = 1e-6;
        let plus = residuals(joints, increment(m, &d, unknown))?;
        d[a] = -1e-6;
        let minus = residuals(joints, increment(m, &d, unknown))?;
        jac.set_column(a, &((plus - minus) / 2e-6));
    }
    let mut weighted = r.clone();
    for (i, j) in joints.iter().enumerate() {
        let norm = r[2 * i].hypot(r[2 * i + 1]);
        let w = ((if j.monocular { 0.25 } else { 1.0 }) * (6.0 / norm.max(6.0))).sqrt();
        for row in [2 * i, 2 * i + 1] {
            weighted[row] *= w;
            for col in 0..n {
                jac[(row, col)] *= w;
            }
        }
    }
    Some((
        jac.transpose() * &jac,
        jac.transpose() * weighted,
        robust_cost(joints, &r),
    ))
}
fn refine(
    joints: &[RegistrationJoint],
    mut model: CameraModel,
    unknown: bool,
) -> Option<(CameraModel, Option<f64>)> {
    let n = if unknown { 7 } else { 6 };
    let mut damping = 1e-3;
    let mut converged = false;
    for _ in 0..65 {
        let (h, g, cost) = normal(joints, model, unknown)?;
        let correction = h.clone().cholesky()?.solve(&(-&g));
        if !correction.iter().all(|v| v.is_finite()) {
            return None;
        }
        // A tiny damped step can be caused by rejection, rather than convergence.
        if correction.norm() < 1e-7 {
            converged = true;
            break;
        }
        let mut damped = h.clone();
        for i in 0..n {
            damped[(i, i)] += damping * (h[(i, i)] + 1e-8);
        }
        let step = damped.lu().solve(&(-g))?;
        if !step.iter().all(|v| v.is_finite()) {
            return None;
        }
        let candidate = increment(model, &step, unknown);
        if unknown
            && !(0.4..=2.5)
                .contains(&(candidate.intrinsics.fx / candidate.intrinsics.size.width as f64))
        {
            damping *= 10.0;
            continue;
        }
        let new_cost = residuals(joints, candidate).map(|r| robust_cost(joints, &r));
        if new_cost.is_some_and(|v| v < cost) {
            model = candidate;
            damping = (damping / 3.0).max(1e-10);
            if correction.norm() < 1e-5 && cost - new_cost? <= 1e-8 * (1.0 + cost) {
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
        return None;
    }
    let focal_std = if unknown {
        let (h, _, cost) = normal(joints, model, true)?;
        let scale = DMatrix::from_diagonal(&h.diagonal().map(|v| 1.0 / v.sqrt()));
        let eigen = (&scale * &h * &scale).symmetric_eigen().eigenvalues;
        if !eigen.iter().all(|v| v.is_finite()) || eigen.min() <= eigen.max() * 1e-9 {
            return None;
        }
        let inv = h.cholesky()?.inverse();
        let variance = inv[(6, 6)] * 2.0 * cost / (2 * joints.len() - n) as f64;
        if !variance.is_finite() || variance < 0.0 {
            return None;
        }
        Some(variance.sqrt())
    } else {
        Some(0.0)
    };
    Some((model, focal_std))
}
fn statistics(frames: &[&RegistrationFrame], model: CameraModel) -> BodyPixelResiduals {
    let mut errors = vec![];
    let mut count = 0;
    let mut failed = 0;
    for f in frames {
        let mut usable = 0;
        for j in &f.joints {
            let e = error(model, j);
            if e < 1e6 && e.is_finite() {
                errors.push(e);
                usable += 1;
            } else {
                failed += 1;
            }
        }
        if usable >= 6 {
            count += 1;
        }
    }
    BodyPixelResiduals {
        samples: errors.len(),
        frames: count,
        failed,
        unavailable: 0,
        median_px: percentile(&errors, 0.5),
        p95_px: percentile(&errors, 0.95),
        rms_px: if errors.is_empty() {
            f64::INFINITY
        } else {
            (errors.iter().map(|v| v * v).sum::<f64>() / errors.len() as f64).sqrt()
        },
    }
}

#[cfg(test)]
mod tests;
