//! Frame-block Schur LM: cameras, lag and shared bone lengths versus 3D joints.
use super::*;
use mocap_core::Quat;
use nalgebra::{DMatrix, DVector};

const GROUPS: usize = 7;
const HUBER: f64 = 6.0;
const BONE_WEIGHT: f64 = 35.0;

#[derive(Clone, Copy)]
enum Parameter {
    Camera(usize, usize),
    Bone(usize),
}
struct Layout {
    parameters: Vec<Parameter>,
    camera: Vec<Vec<(usize, usize)>>,
    bones: [usize; GROUPS],
}
impl Layout {
    fn new(cameras: &[Camera]) -> Self {
        let mut parameters = Vec::new();
        let mut camera = vec![Vec::new(); cameras.len()];
        for (c, cam) in cameras.iter().enumerate() {
            for p in 0..12 {
                if (c == 0 && (p < 6 || p == 11)) || (cam.known.is_some() && (6..11).contains(&p)) {
                    continue;
                }
                camera[c].push((parameters.len(), p));
                parameters.push(Parameter::Camera(c, p));
            }
        }
        let bones = std::array::from_fn(|b| {
            let n = parameters.len();
            parameters.push(Parameter::Bone(b));
            n
        });
        Self {
            parameters,
            camera,
            bones,
        }
    }
}
struct Local {
    h: DMatrix<f64>,
    cross: DMatrix<f64>,
    g: DVector<f64>,
}
struct Normal {
    h: DMatrix<f64>,
    g: DVector<f64>,
    local: Vec<Local>,
    cost: f64,
    residuals: usize,
}
type SchurSystem = (DMatrix<f64>, DVector<f64>, Vec<DMatrix<f64>>);
pub(super) struct Fit {
    pub focal_std: Vec<Option<f64>>,
    pub lag_std: Vec<Option<f64>>,
    pub converged: bool,
    pub diagnostics: BodyOptimizationDiagnostics,
}

fn change(model: &mut CameraModel, lag: &mut f64, parameter: usize, amount: f64) {
    match parameter {
        0..=2 => {
            let mut r = Vec3::zeros();
            r[parameter] = amount;
            model.extrinsics.rotation = Quat::from_scaled_axis(r) * model.extrinsics.rotation;
        }
        3..=5 => model.extrinsics.translation[parameter - 3] += amount,
        6 => {
            model.intrinsics.fx *= amount.exp();
            model.intrinsics.fy *= amount.exp();
        }
        7 => model.intrinsics.cx += amount * model.intrinsics.size.width as f64,
        8 => model.intrinsics.cy += amount * model.intrinsics.size.height as f64,
        9 => model.intrinsics.distortion.k1 += amount,
        10 => model.intrinsics.distortion.k2 += amount,
        11 => *lag += amount,
        _ => unreachable!(),
    }
}
fn loss(r: f64) -> (f64, f64) {
    let n = r.abs();
    if n <= HUBER {
        (r * r, 1.0)
    } else {
        (2.0 * HUBER * n - HUBER * HUBER, HUBER / n)
    }
}
fn add(normal: &mut Normal, frame: usize, r: f64, global: &[(usize, f64)], local: &[(usize, f64)]) {
    let (cost, weight) = loss(r);
    normal.cost += cost;
    normal.residuals += 1;
    for &(i, x) in global {
        normal.g[i] += weight * x * r;
        for &(j, y) in global {
            normal.h[(i, j)] += weight * x * y;
        }
    }
    let block = &mut normal.local[frame];
    for &(i, x) in local {
        block.g[i] += weight * x * r;
        for &(j, y) in local {
            block.h[(i, j)] += weight * x * y;
        }
        for &(j, y) in global {
            block.cross[(i, j)] += weight * x * y;
        }
    }
}
fn prior(normal: &mut Normal, r: f64, jac: &[(usize, f64)]) {
    normal.cost += r * r;
    for &(i, x) in jac {
        normal.g[i] += r * x;
        for &(j, y) in jac {
            normal.h[(i, j)] += x * y;
        }
    }
}

struct Problem<'a> {
    cameras: &'a [Camera],
    samples: &'a [Sample],
    layout: Layout,
    masks: Vec<Vec<[bool; JOINTS]>>,
    baseline: f64,
}
impl Problem<'_> {
    fn normal(
        &self,
        e: &Estimate,
        bones: &[f64; GROUPS],
        derivatives: bool,
        lens_prior: bool,
    ) -> Option<Normal> {
        let n = self.layout.parameters.len();
        let mut normal = Normal {
            h: DMatrix::zeros(n, n),
            g: DVector::zeros(n),
            local: (0..self.samples.len())
                .map(|_| Local {
                    h: DMatrix::zeros(JOINTS * 3, JOINTS * 3),
                    cross: DMatrix::zeros(JOINTS * 3, n),
                    g: DVector::zeros(JOINTS * 3),
                })
                .collect(),
            cost: 0.0,
            residuals: 0,
        };
        for (f, sample) in self.samples.iter().enumerate() {
            for (c, model) in e.models.iter().enumerate() {
                let observed = interpolate(&self.cameras[c], sample.time + e.lags[c]);
                let plus = interpolate(&self.cameras[c], sample.time + e.lags[c] + 1e-4);
                let minus = interpolate(&self.cameras[c], sample.time + e.lags[c] - 1e-4);
                let scale = 720.0 / model.intrinsics.size.height as f64;
                for (j, p) in e.points[f].iter().enumerate() {
                    let Some(p) = p else {
                        continue;
                    };
                    if !self.masks[f][c][j] {
                        continue;
                    }
                    let Some(pixel) = observed[j] else {
                        // Reject the trial: finite penalties can reward dropping
                        // a sufficiently large outlier by shifting into a gap.
                        return None;
                    };
                    let projected = model.project(p)?;
                    let residual = (projected - pixel) * scale;
                    if !residual.iter().all(|v| v.is_finite()) {
                        return None;
                    }
                    if !derivatives {
                        normal.cost += loss(residual.x).0 + loss(residual.y).0;
                        continue;
                    }
                    let mut global = Vec::new();
                    for &(index, parameter) in &self.layout.camera[c] {
                        let d = if parameter == 11 {
                            plus[j]
                                .zip(minus[j])
                                .map(|(a, b)| (b - a) / (2e-4))
                                .unwrap_or_default()
                        } else {
                            let mut model_plus = *model;
                            let mut lag = e.lags[c];
                            change(&mut model_plus, &mut lag, parameter, 1e-6);
                            (model_plus.project(p)? - projected) / 1e-6
                        } * scale;
                        global.push((index, d));
                    }
                    let mut local = [Vector2::zeros(); 3];
                    for axis in 0..3 {
                        let mut q = *p;
                        q[axis] += 1e-6;
                        local[axis] = (model.project(&q)? - projected) * (scale / 1e-6);
                    }
                    for axis in 0..2 {
                        let g: Vec<_> = global.iter().map(|(i, d)| (*i, d[axis])).collect();
                        let l: Vec<_> = (0..3).map(|k| (j * 3 + k, local[k][axis])).collect();
                        add(&mut normal, f, residual[axis], &g, &l);
                    }
                }
            }
            for &(a, b, group) in BONES {
                let Some((a_point, b_point)) = e.points[f][a].zip(e.points[f][b]) else {
                    continue;
                };
                let diff = a_point - b_point;
                let length = diff.norm();
                if length < 1e-8 {
                    return None;
                }
                // Log lengths impose symmetry and constancy, but no population ratios.
                let r = BONE_WEIGHT * (length / bones[group] - 1.0);
                if !derivatives {
                    normal.cost += loss(r).0;
                    continue;
                }
                let d = diff * (BONE_WEIGHT / (length * bones[group]));
                let l: Vec<_> = (0..3)
                    .flat_map(|k| [(a * 3 + k, d[k]), (b * 3 + k, -d[k])])
                    .collect();
                add(
                    &mut normal,
                    f,
                    r,
                    &[(
                        self.layout.bones[group],
                        -BONE_WEIGHT * length / bones[group],
                    )],
                    &l,
                );
            }
        }
        // The reference camera fixes SE(3); a seed baseline fixes similarity scale.
        let t = e.models[1].extrinsics.translation;
        let length = t.norm();
        let jac: Vec<_> = self.layout.camera[1]
            .iter()
            .filter_map(|&(i, p)| {
                if (3..6).contains(&p) {
                    Some((i, t[p - 3] / length * 1000.0 / self.baseline))
                } else {
                    None
                }
            })
            .collect();
        prior(&mut normal, 1000.0 * (length / self.baseline - 1.0), &jac);
        if lens_prior {
            for (c, cam) in self.cameras.iter().enumerate() {
                if cam.known.is_some() {
                    continue;
                }
                let i = &e.models[c].intrinsics;
                for &(index, p) in &self.layout.camera[c] {
                    let (r, d) = match p {
                        7 => (
                            (i.cx - (cam.size.width as f64 - 1.0) * 0.5)
                                / (cam.size.width as f64 * 0.1),
                            10.0,
                        ),
                        8 => (
                            (i.cy - (cam.size.height as f64 - 1.0) * 0.5)
                                / (cam.size.height as f64 * 0.1),
                            10.0,
                        ),
                        9 => (i.distortion.k1, 1.0),
                        10 => (i.distortion.k2, 1.0),
                        _ => continue,
                    };
                    prior(&mut normal, r, &[(index, d)]);
                }
            }
        }
        normal.cost.is_finite().then_some(normal)
    }
}

impl Normal {
    fn schur(&self, damping: f64) -> Option<SchurSystem> {
        let mut h = self.h.clone();
        let mut g = self.g.clone();
        let mut eliminated = Vec::new();
        for i in 0..h.nrows() {
            h[(i, i)] += damping * (h[(i, i)] + 1e-6);
        }
        for l in &self.local {
            let mut u = l.h.clone();
            for i in 0..u.nrows() {
                u[(i, i)] += damping * (u[(i, i)] + 1e-6) + 1e-10;
            }
            let mut rhs = l.cross.clone().insert_column(l.cross.ncols(), 0.0);
            rhs.set_column(l.cross.ncols(), &l.g);
            let solved = u.cholesky()?.solve(&rhs);
            let v = solved.columns(0, l.cross.ncols());
            h -= l.cross.transpose() * v;
            g -= l.cross.transpose() * solved.column(l.cross.ncols());
            eliminated.push(solved);
        }
        Some((h, g, eliminated))
    }
    fn step(&self, damping: f64) -> Option<(DVector<f64>, Vec<DVector<f64>>)> {
        let (h, g, eliminated) = self.schur(damping)?;
        let global = h.lu().solve(&(-g))?;
        let local = eliminated
            .iter()
            .map(|v| -(v.columns(0, global.len()) * &global + v.column(global.len())))
            .collect();
        Some((global, local))
    }
}

fn valid(e: &Estimate, cameras: &[Camera]) -> bool {
    e.models.iter().zip(cameras).all(|(m, c)| {
        let i = &m.intrinsics;
        let w = c.size.width as f64;
        let h = c.size.height as f64;
        crate::geometry::check_intrinsics(i).is_ok()
            && (c.known.is_some()
                || (i.fx > w * 0.3
                    && i.fx < w * 3.0
                    && i.cx > w * 0.2
                    && i.cx < w * 0.8
                    && i.cy > h * 0.2
                    && i.cy < h * 0.8
                    && i.distortion.k1.abs() < 1.5
                    && i.distortion.k2.abs() < 2.0))
    }) && e.lags.iter().all(|v| v.abs() <= LAG)
}

fn stable_mask(camera: &Camera, time: f64) -> [bool; JOINTS] {
    let center = interpolate(camera, time);
    let before = interpolate(camera, time - 0.012);
    let after = interpolate(camera, time + 0.012);
    std::array::from_fn(|j| center[j].is_some() && before[j].is_some() && after[j].is_some())
}

pub(super) fn refine(
    cameras: &[Camera],
    samples: &[Sample],
    e: &mut Estimate,
    iterations: usize,
) -> Fit {
    let layout = Layout::new(cameras);
    let mut bones = std::array::from_fn(|group| {
        let lengths: Vec<_> = e
            .points
            .iter()
            .flat_map(|s| {
                BONES
                    .iter()
                    .filter(move |(_, _, g)| *g == group)
                    .filter_map(|&(a, b, _)| s[a].zip(s[b]).map(|(a, b)| (a - b).norm()))
            })
            .collect();
        percentile(&lengths, 0.5)
    });
    let masks: Vec<Vec<[bool; JOINTS]>> = samples
        .iter()
        .map(|s| {
            cameras
                .iter()
                .enumerate()
                .map(|(c, cam)| {
                    // A valid isolated timestamp is not differentiable in lag.
                    // Keep a fixed support mask around the coarse lag solution.
                    stable_mask(cam, s.time + e.lags[c])
                })
                .collect()
        })
        .collect();
    for (f, frame) in e.points.iter_mut().enumerate() {
        for (j, point) in frame.iter_mut().enumerate() {
            if masks[f].iter().filter(|c| c[j]).count() < 2 {
                *point = None;
            }
        }
    }
    let problem = Problem {
        cameras,
        samples,
        layout,
        masks,
        baseline: e.models[1].extrinsics.translation.norm(),
    };
    let mut result = Fit {
        focal_std: cameras.iter().map(|c| c.known.map(|_| 0.0)).collect(),
        lag_std: (0..cameras.len())
            .map(|c| (c == 0).then_some(0.0))
            .collect(),
        converged: false,
        diagnostics: BodyOptimizationDiagnostics {
            iterations: 0,
            accepted_steps: 0,
            initial_cost: 0.0,
            final_cost: 0.0,
            converged: false,
        },
    };
    if bones.iter().any(|b| !b.is_finite() || *b < 1e-5) || problem.baseline < 1e-6 {
        return result;
    }
    let mut damping = 1e-3;
    for iteration in 0..iterations {
        let Some(normal) = problem.normal(e, &bones, true, true) else {
            break;
        };
        result.diagnostics.iterations = iteration + 1;
        if iteration == 0 {
            result.diagnostics.initial_cost = normal.cost;
        }
        result.diagnostics.final_cost = normal.cost;
        let Some((global, local)) = normal.step(damping) else {
            damping *= 10.0;
            continue;
        };
        if !global
            .iter()
            .chain(local.iter().flat_map(|v| v.iter()))
            .all(|v| v.is_finite())
        {
            break;
        }
        if global.norm() + local.iter().map(DVector::norm).sum::<f64>() < 1e-4
            && let Some((correction, points)) = normal.step(1e-10)
            && correction.norm() + points.iter().map(DVector::norm).sum::<f64>() < 1e-5
        {
            result.converged = true;
            break;
        }
        let mut candidate = e.clone();
        let mut candidate_bones = bones;
        for (parameter, step) in problem.layout.parameters.iter().zip(global.iter()) {
            match *parameter {
                Parameter::Camera(c, p) => {
                    change(&mut candidate.models[c], &mut candidate.lags[c], p, *step)
                }
                Parameter::Bone(b) => candidate_bones[b] *= step.exp(),
            }
        }
        for (s, step) in candidate.points.iter_mut().zip(&local) {
            for (j, p) in s.iter_mut().enumerate() {
                if let Some(p) = p {
                    p.coords += Vec3::new(step[j * 3], step[j * 3 + 1], step[j * 3 + 2]);
                }
            }
        }
        let candidate_cost = if valid(&candidate, cameras) {
            problem
                .normal(&candidate, &candidate_bones, false, true)
                .map(|n| n.cost)
        } else {
            None
        };
        if let Some(cost) = candidate_cost
            && cost < normal.cost
        {
            let relative = (normal.cost - cost) / normal.cost.max(1.0);
            *e = candidate;
            result.diagnostics.accepted_steps += 1;
            result.diagnostics.final_cost = cost;
            bones = candidate_bones;
            damping = (damping * 0.3).max(1e-9);
            if iteration >= 4 && relative < 1e-6 && damping < 1e-2 {
                result.converged = true;
                break;
            }
        } else {
            damping *= 10.0;
            if damping > 1e10 {
                break;
            }
        }
    }
    if let Some(normal) = problem.normal(e, &bones, true, false)
        && let Some((information, _, _)) = normal.schur(0.0)
        && let Some(factor) = ((&information + information.transpose()) * 0.5).cholesky()
    {
        let covariance = factor.inverse();
        let fitted_points = e.points.iter().flatten().flatten().count();
        let degrees_of_freedom = normal
            .residuals
            .saturating_sub(fitted_points * 3 + problem.layout.parameters.len())
            .max(1);
        let variance = (normal.cost / degrees_of_freedom as f64).max(1.0);
        for (c, cam) in cameras.iter().enumerate() {
            if cam.known.is_some() {
                result.focal_std[c] = Some(0.0);
            }
            if c == 0 {
                result.lag_std[c] = Some(0.0);
            }
            for &(index, p) in &problem.layout.camera[c] {
                let v = covariance[(index, index)] * variance;
                if v.is_finite() && v > 0.0 {
                    if p == 6 {
                        result.focal_std[c] = Some(v.sqrt());
                    }
                    if p == 11 {
                        result.lag_std[c] = Some(v.sqrt());
                    }
                }
            }
        }
    }
    result.diagnostics.converged = result.converged;
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::{DeviceId, Distortion, Extrinsics};

    #[test]
    fn isolated_detection_does_not_pin_lag_to_a_timestamp() {
        let mut camera = Camera {
            id: CameraKey {
                device: DeviceId::LOCAL,
                index: 0,
            },
            size: ImageSize {
                width: 1280,
                height: 720,
            },
            known: None,
            frames: (0..5)
                .map(|f| Frame {
                    time: f as f64 * 0.02,
                    pixels: [Some(Vector2::new(100.0 + f as f64, 200.0)); JOINTS],
                })
                .collect(),
        };
        camera.frames[1].pixels[0] = None;
        assert!(interpolate(&camera, 0.04)[0].is_some());
        assert!(interpolate(&camera, 0.04 - 1e-8)[0].is_none());
        let mask = stable_mask(&camera, 0.04);
        assert!(!mask[0]);
        assert!(mask[1..].iter().all(|v| *v));
    }

    #[test]
    fn schur_gradient_matches_objective_for_camera_lag_bones_and_points() {
        let size = ImageSize {
            width: 1280,
            height: 720,
        };
        let intrinsics = Intrinsics {
            size,
            fx: 900.0,
            fy: 900.0,
            cx: 639.5,
            cy: 359.5,
            distortion: Distortion {
                k1: -0.04,
                k2: 0.01,
                ..Default::default()
            },
            revision: 1,
        };
        let models = vec![
            CameraModel {
                intrinsics,
                extrinsics: Extrinsics::identity(),
            },
            CameraModel {
                intrinsics,
                extrinsics: Extrinsics {
                    rotation: Quat::from_euler_angles(0.01, 0.15, 0.0),
                    translation: Vec3::new(-1.0, 0.0, 0.0),
                },
            },
        ];
        let point = |j: usize, t: f64| {
            Point3::new(
                (j % 5) as f64 * 0.12 - 0.3 + t * 0.04,
                (j / 5) as f64 * 0.11 - 0.2,
                3.0 + j as f64 * 0.01 + t * 0.03,
            )
        };
        let cameras: Vec<_> = models
            .iter()
            .enumerate()
            .map(|(c, m)| Camera {
                id: CameraKey {
                    device: DeviceId::LOCAL,
                    index: c as u32,
                },
                size,
                known: if c == 1 { Some(intrinsics) } else { None },
                frames: (0..30)
                    .map(|f| {
                        let time = f as f64 * 0.02;
                        Frame {
                            time,
                            pixels: std::array::from_fn(|j| m.project(&point(j, time))),
                        }
                    })
                    .collect(),
            })
            .collect();
        let samples: Vec<_> = [0.205, 0.405]
            .iter()
            .map(|&time| Sample {
                time,
                pixels: cameras.iter().map(|c| interpolate(c, time)).collect(),
            })
            .collect();
        let e = Estimate {
            models,
            lags: vec![0.0, 0.002],
            points: samples
                .iter()
                .map(|s| {
                    std::array::from_fn(|j| {
                        Some(point(j, s.time) + Vec3::new(0.0001, -0.0002, 0.0001))
                    })
                })
                .collect(),
        };
        let bones = std::array::from_fn(|g| {
            let &(a, b, _) = BONES.iter().find(|(_, _, group)| *group == g).unwrap();
            (e.points[0][a].unwrap() - e.points[0][b].unwrap()).norm()
        });
        let problem = Problem {
            cameras: &cameras,
            samples: &samples,
            layout: Layout::new(&cameras),
            masks: vec![vec![[true; JOINTS]; 2]; 2],
            baseline: 1.0,
        };
        let normal = problem.normal(&e, &bones, true, true).unwrap();
        for (index, parameter) in problem.layout.parameters.iter().enumerate() {
            let mut costs = [0.0; 2];
            for (side, delta) in [-1e-6, 1e-6].into_iter().enumerate() {
                let mut trial = e.clone();
                let mut lengths = bones;
                match *parameter {
                    Parameter::Camera(c, p) => {
                        change(&mut trial.models[c], &mut trial.lags[c], p, delta)
                    }
                    Parameter::Bone(b) => lengths[b] *= delta.exp(),
                }
                costs[side] = problem.normal(&trial, &lengths, false, true).unwrap().cost;
            }
            let numerical = (costs[1] - costs[0]) / 2e-6;
            assert!(
                (numerical - 2.0 * normal.g[index]).abs() < 0.002 * (1.0 + numerical.abs()),
                "parameter {index}: {numerical} vs {}",
                2.0 * normal.g[index]
            );
        }
        for axis in 0..3 {
            let mut trial = e.clone();
            trial.points[0][5].as_mut().unwrap()[axis] += 1e-6;
            let plus = problem.normal(&trial, &bones, false, true).unwrap().cost;
            trial.points[0][5].as_mut().unwrap()[axis] -= 2e-6;
            let minus = problem.normal(&trial, &bones, false, true).unwrap().cost;
            let numerical = (plus - minus) / 2e-6;
            assert!(
                (numerical - 2.0 * normal.local[0].g[15 + axis]).abs()
                    < 0.002 * (1.0 + numerical.abs())
            );
        }
        let (global, local) = normal.step(1e-3).unwrap();
        let mut global_residual = &normal.g + &normal.h * &global;
        for (block, step) in normal.local.iter().zip(&local) {
            global_residual += block.cross.transpose() * step;
            let mut local_residual = &block.g + &block.h * step + &block.cross * &global;
            for i in 0..step.len() {
                local_residual[i] += (1e-3 * (block.h[(i, i)] + 1e-6) + 1e-10) * step[i];
            }
            assert!(local_residual.norm() < 1e-7);
        }
        for i in 0..global.len() {
            global_residual[i] += 1e-3 * (normal.h[(i, i)] + 1e-6) * global[i];
        }
        assert!(global_residual.norm() < 1e-7);
    }
}
