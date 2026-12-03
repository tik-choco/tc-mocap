use super::*;
use crate::geometry::{nearest_rotation, percentile};
use mocap_core::{Distortion, Extrinsics, Quat};
use nalgebra::{DMatrix, DVector, Matrix4, SMatrix, SymmetricEigen};

const HUBER: f64 = 6.0;
const TRIM: f64 = 24.0;
type SparseJacobian = Vec<(usize, Vector2<f64>)>;

#[derive(Clone)]
pub(super) struct Estimate {
    pub models: Vec<CameraModel>,
    pub offsets: [Vec3; 3],
    pub lags: Vec<f64>,
}

struct Layout {
    starts: Vec<usize>,
    lengths: Vec<usize>,
    offsets: usize,
    n: usize,
}
impl Layout {
    fn new(s: &VrAnchoredCalibration) -> Self {
        let mut n = 0;
        let mut starts = Vec::new();
        let mut lengths = Vec::new();
        for c in &s.cameras {
            starts.push(n);
            let len = if c.known.is_some() { 7 } else { 12 };
            lengths.push(len);
            n += len;
        }
        Self {
            starts,
            lengths,
            offsets: n,
            n: n + if s.fixed_offsets.is_some() { 0 } else { 9 },
        }
    }
    fn lag(&self, c: usize) -> usize {
        self.starts[c] + self.lengths[c] - 1
    }
}

pub(super) fn solve(s: &VrAnchoredCalibration) -> VrAnchoredReport {
    let mut report = VrAnchoredReport {
        vr_source: s.vr_source,
        cameras: Vec::new(),
        offsets_m: [Vec3::zeros(); 3],
        cross_camera: None,
        leave_one_out: Vec::new(),
        conditioning_ratio: 0.0,
        confidence: match s.cameras.len() {
            0 | 1 => CalibrationConfidence::SingleCameraUnverified,
            2 => CalibrationConfidence::TwoCameraConsistencyOnly,
            _ => CalibrationConfidence::IndependentMultiCamera,
        },
        method: "vr_anchored_experimental_v1".into(),
        world_kind: "received_vr_space".into(),
        failed_gates: Vec::new(),
        passed: false,
    };
    if s.vr.iter().any(|v| v.is_empty()) {
        fail(&mut report, None, VrAnchoredGate::NeedVr);
    }
    let obs = s.observations();
    if obs.is_empty() || s.cameras.is_empty() {
        fail(&mut report, None, VrAnchoredGate::Samples);
        return report;
    }
    let split = s.split_time().expect("nonempty observations have frames");
    let train: Vec<_> = obs
        .iter()
        .copied()
        .filter(|o| o.time < split - GUARD)
        .collect();
    let hold: Vec<_> = obs
        .iter()
        .copied()
        .filter(|o| o.time > split + GUARD)
        .collect();
    for (c, cam) in s.cameras.iter().enumerate() {
        let p = validation::progress(s, c, &train, None, 0.0);
        let v = validation::progress(s, c, &hold, None, 0.0);
        let all = validation::progress(s, c, &obs, None, 0.0);
        validation::collection_gates(&mut report, &p, s.config, cam.known.is_none());
        if p.samples
            .iter()
            .chain(v.samples.iter())
            .any(|n| *n < s.config.min_samples_per_device)
        {
            fail(&mut report, Some(cam.id), VrAnchoredGate::Samples);
        }
        if all.duration_s < s.config.min_duration_s {
            fail(&mut report, Some(cam.id), VrAnchoredGate::Duration);
        }
    }
    // Reject grossly insufficient geometry before any DLT or covariance inverse.
    if !report.failed_gates.is_empty() {
        return report;
    }
    let mut e = Estimate {
        models: Vec::new(),
        offsets: s.fixed_offsets.unwrap_or([Vec3::zeros(); 3]),
        lags: Vec::new(),
    };
    let fit_obs = thin(&train, s.cameras.len(), 360);
    for c in 0..s.cameras.len() {
        let samples: Vec<_> = fit_obs.iter().copied().filter(|o| o.camera == c).collect();
        let mut best: Option<(f64, CameraModel, f64)> = None;
        for k in -10..=10 {
            let lag = f64::from(k) * 0.02;
            if let Some(model) = initial(s, c, &samples, lag) {
                let errors: Vec<_> = samples
                    .iter()
                    .filter_map(|o| {
                        let p = s.interpolate(o.device, o.time + lag)?;
                        let offset = s.fixed_offsets.map_or(Vec3::zeros(), |v| v[o.device]);
                        Some(
                            (model.project(&Point3::from(p.position + p.rotation * offset))?
                                - o.pixel)
                                .norm(),
                        )
                    })
                    .collect();
                let score = percentile(&errors, 0.5);
                if errors.len() == samples.len() && best.as_ref().is_none_or(|b| score < b.0) {
                    best = Some((score, model, lag));
                }
            }
        }
        if let Some((_, model, lag)) = best {
            e.models.push(model);
            e.lags.push(lag);
        } else {
            fail(
                &mut report,
                Some(s.cameras[c].id),
                VrAnchoredGate::Initialization,
            );
        }
    }
    if e.models.len() != s.cameras.len() {
        return report;
    }
    let layout = Layout::new(s);
    let _ = optimize(s, &fit_obs, &layout, &mut e, 70, &[], false);
    let retained: Vec<_> = fit_obs
        .iter()
        .copied()
        .filter(|o| error(s, &e, o).is_some_and(|r| r.norm() <= TRIM))
        .collect();
    if retained.len() < layout.n {
        fail(&mut report, None, VrAnchoredGate::TooManyOutliers);
        return report;
    }
    optimize(s, &retained, &layout, &mut e, 70, &[], false);
    // Spatial parameters and offsets are reoptimized at 2-ms neighbouring lags.
    // Continuous LM provides the centre; the final reported lag is on that grid.
    for c in 0..s.cameras.len() {
        let centre = (e.lags[c] / 0.002).round() * 0.002;
        let mut best = None;
        for shift in -1..=1 {
            let lag = (centre + f64::from(shift) * 0.002).clamp(-LAG, LAG);
            let mut trial = e.clone();
            trial.lags[c] = lag;
            optimize(s, &retained, &layout, &mut trial, 15, &[c], false);
            let score = cost(s, &retained, &trial);
            if best.as_ref().is_none_or(|b: &(f64, Estimate)| score < b.0) {
                best = Some((score, trial));
            }
        }
        if let Some((_, trial)) = best {
            e = trial;
        }
    }
    for lag in &mut e.lags {
        *lag = (*lag / 0.002).round() * 0.002;
    }
    let frozen: Vec<_> = (0..s.cameras.len()).collect();
    let converged = optimize(s, &retained, &layout, &mut e, 30, &frozen, false);
    // The final full free-parameter stationarity check tolerates the 1-ms grid error.
    let (h, g, _, _) = normal(s, &retained, &layout, &e, true, true);
    let stationarity = (0..layout.n)
        .filter(|i| !(0..s.cameras.len()).any(|c| layout.lag(c) == *i))
        .map(|i| g[i].abs() / h[(i, i)].sqrt().max(1e-12))
        .fold(0.0, f64::max);
    if !h.iter().chain(g.iter()).all(|v| v.is_finite()) || (!converged && stationarity > 0.05) {
        fail(&mut report, None, VrAnchoredGate::OptimizerNotConverged);
    }
    let (data_h, _, sse, rows) = normal(s, &retained, &layout, &e, false, false);
    if !sse.is_finite() || !data_h.iter().all(|v| v.is_finite()) {
        fail(&mut report, None, VrAnchoredGate::Conditioning);
        return report;
    }
    let mut normalized = data_h.clone();
    for r in 0..layout.n {
        for c in 0..layout.n {
            normalized[(r, c)] /= (data_h[(r, r)] * data_h[(c, c)]).sqrt().max(1e-30);
        }
    }
    let eig = SymmetricEigen::new(normalized).eigenvalues;
    let ratio = (eig.min().max(0.0) / eig.max().max(1e-30)).sqrt();
    report.conditioning_ratio = ratio;
    if !ratio.is_finite() || ratio < s.config.min_condition_ratio {
        fail(&mut report, None, VrAnchoredGate::Conditioning);
    }
    let covariance = if ratio > 1e-8 {
        data_h
            .clone()
            .try_inverse()
            .map(|m| m * (sse / (rows.saturating_sub(layout.n).max(1) as f64)).max(1e-6))
    } else {
        None
    };
    let std = |i: usize| {
        covariance.as_ref().map_or(f64::INFINITY, |m| {
            if m[(i, i)] >= 0.0 {
                m[(i, i)].sqrt()
            } else {
                f64::INFINITY
            }
        })
    };
    for (c, cam) in s.cameras.iter().enumerate() {
        let model = e.models[c];
        let train_stats = validation::residuals(s, &e, &train, c);
        let hold_stats = validation::residuals(s, &e, &hold, c);
        let p = validation::progress(s, c, &retained, Some((model, e.offsets)), e.lags[c]);
        validation::collection_gates(&mut report, &p, s.config, cam.known.is_none());
        if p.depth_ratio
            .is_none_or(|v| !v.is_finite() || v < s.config.min_depth_ratio)
        {
            fail(&mut report, Some(cam.id), VrAnchoredGate::DepthSpread);
        }
        if p.samples
            .iter()
            .any(|n| *n < s.config.min_samples_per_device)
        {
            fail(&mut report, Some(cam.id), VrAnchoredGate::Samples);
        }
        let known = cam.known.is_some();
        let focal = if known {
            0.0
        } else {
            std(layout.starts[c] + 6) * model.intrinsics.fx
        };
        let principal = if known {
            [0.0; 2]
        } else {
            [
                std(layout.starts[c] + 7) * f64::from(cam.size.width),
                std(layout.starts[c] + 8) * f64::from(cam.size.width),
            ]
        };
        let lag_std = std(layout.lag(c));
        if !focal.is_finite() || focal / model.intrinsics.fx > s.config.max_focal_relative_std {
            fail(&mut report, Some(cam.id), VrAnchoredGate::FocalUncertainty);
        }
        if principal.iter().any(|v| {
            !v.is_finite() || *v / f64::from(cam.size.width) > s.config.max_principal_std_fraction
        }) {
            fail(
                &mut report,
                Some(cam.id),
                VrAnchoredGate::PrincipalUncertainty,
            );
        }
        if !lag_std.is_finite() || lag_std > 0.015 {
            fail(&mut report, Some(cam.id), VrAnchoredGate::TimeUnobservable);
        }
        if e.lags[c].abs() >= 0.196 {
            fail(&mut report, Some(cam.id), VrAnchoredGate::TimeAtBoundary);
        }
        validation::residual_gates(&mut report, Some(cam.id), &train_stats, s.config, false);
        validation::residual_gates(&mut report, Some(cam.id), &hold_stats, s.config, true);
        if !physical(&model, cam.known.is_none()) {
            fail(&mut report, Some(cam.id), VrAnchoredGate::InvalidGeometry);
        }
        report.cameras.push(CameraCalibration {
            camera: cam.id,
            model,
            world_from_camera: Pose3 {
                position: model.extrinsics.center().coords,
                rotation: model.extrinsics.rotation.inverse(),
            },
            lag_s: e.lags[c],
            training: train_stats,
            holdout: hold_stats,
            focal_std_px: focal,
            principal_std_px: principal,
            lag_std_s: lag_std,
            training_progress: p,
        });
    }
    // Profile distant time minima with all other parameters (including offsets)
    // free. Constant-velocity/twist ambiguity cannot be cured with priors.
    let mut reference = e.clone();
    optimize(s, &retained, &layout, &mut reference, 25, &[], true);
    let optimum = data_cost(s, &retained, &reference);
    for c in 0..s.cameras.len() {
        for index in -5..=5 {
            let lag = f64::from(index) * 0.04;
            if (lag - reference.lags[c]).abs() < 0.04 {
                continue;
            }
            let mut alternative = reference.clone();
            alternative.lags[c] = lag;
            optimize(s, &retained, &layout, &mut alternative, 5, &[c], true);
            optimize(s, &retained, &layout, &mut alternative, 15, &[], true);
            if (alternative.lags[c] - reference.lags[c]).abs() >= 0.04
                && data_cost(s, &retained, &alternative)
                    <= optimum * 1.01 + 0.02 * retained.len() as f64
            {
                fail(
                    &mut report,
                    Some(s.cameras[c].id),
                    VrAnchoredGate::TimeUnobservable,
                );
                break;
            }
        }
    }
    for d in 0..3 {
        let norm = e.offsets[d].norm();
        if !norm.is_finite() || norm > s.vr_source.offset_limit_m(d) {
            fail(&mut report, None, VrAnchoredGate::OffsetMagnitude);
        }
    }
    report.offsets_m = e.offsets;
    validation::cross_validate(s, &e, &hold, &mut report);
    report.passed = report.failed_gates.is_empty();
    report
}

fn thin(obs: &[Observation], cameras: usize, cap: usize) -> Vec<Observation> {
    let mut out = Vec::new();
    for c in 0..cameras {
        for d in 0..3 {
            let v: Vec<_> = obs
                .iter()
                .filter(|o| o.camera == c && o.device == d)
                .copied()
                .collect();
            let n = v.len().min(cap / 3);
            for k in 0..n {
                out.push(v[k * v.len() / n]);
            }
        }
    }
    out
}

pub(super) fn world(s: &VrAnchoredCalibration, e: &Estimate, o: &Observation) -> Option<Point3> {
    let p = s.interpolate(o.device, o.time + e.lags[o.camera])?;
    Some(Point3::from(p.position + p.rotation * e.offsets[o.device]))
}
pub(super) fn error(
    s: &VrAnchoredCalibration,
    e: &Estimate,
    o: &Observation,
) -> Option<Vector2<f64>> {
    let r = (e.models[o.camera].project(&world(s, e, o)?)? - o.pixel)
        * (720.0 / f64::from(s.cameras[o.camera].size.height));
    r.iter().all(|x| x.is_finite()).then_some(r)
}

fn huber(n: f64) -> f64 {
    if n <= HUBER {
        0.5 * n * n
    } else {
        HUBER * (n - 0.5 * HUBER)
    }
}
fn cost(s: &VrAnchoredCalibration, obs: &[Observation], e: &Estimate) -> f64 {
    let mut sum = data_cost(s, obs, e);
    for (c, cam) in s.cameras.iter().enumerate() {
        if cam.known.is_none() {
            let i = e.models[c].intrinsics;
            let sigma = f64::from(cam.size.width) * 0.05;
            sum += 0.5 * ((i.cx - (f64::from(cam.size.width) - 1.0) * 0.5) / sigma).powi(2);
            sum += 0.5 * ((i.cy - (f64::from(cam.size.height) - 1.0) * 0.5) / sigma).powi(2);
            sum += 0.5 * (i.distortion.k1 / 0.5).powi(2) + 0.5 * (i.distortion.k2 / 0.5).powi(2);
        }
    }
    sum
}
fn data_cost(s: &VrAnchoredCalibration, obs: &[Observation], e: &Estimate) -> f64 {
    let mut sum = 0.0;
    for o in obs {
        let Some(r) = error(s, e, o) else {
            return f64::INFINITY;
        };
        sum += huber(r.norm());
    }
    sum
}

// Analytic spatial Jacobians; a central 1-ms derivative includes VR rotation.
fn derivatives(
    s: &VrAnchoredCalibration,
    e: &Estimate,
    o: &Observation,
    l: &Layout,
) -> Option<(Vector2<f64>, SparseJacobian)> {
    let c = o.camera;
    let cam = e.models[c];
    let i = cam.intrinsics;
    let pose = s.interpolate(o.device, o.time + e.lags[c])?;
    let pw = pose.position + pose.rotation * e.offsets[o.device];
    let rotated = cam.extrinsics.rotation * pw;
    let pc = rotated + cam.extrinsics.translation;
    if pc.z <= 0.01 {
        return None;
    }
    let x = pc.x / pc.z;
    let y = pc.y / pc.z;
    let r2 = x * x + y * y;
    let d = i.distortion;
    let radial = 1.0 + d.k1 * r2 + d.k2 * r2 * r2 + d.k3 * r2 * r2 * r2;
    let dr = 2.0 * (d.k1 + 2.0 * d.k2 * r2 + 3.0 * d.k3 * r2 * r2);
    let a = i.fx * (radial + x * x * dr + 2.0 * d.p1 * y + 6.0 * d.p2 * x);
    let b = i.fx * (x * y * dr + 2.0 * d.p1 * x + 2.0 * d.p2 * y);
    let cc = i.fy * (x * y * dr + 2.0 * d.p1 * x + 2.0 * d.p2 * y);
    let dd = i.fy * (radial + y * y * dr + 6.0 * d.p1 * y + 2.0 * d.p2 * x);
    let scale = 720.0 / f64::from(i.size.height);
    let j =
        SMatrix::<f64, 2, 3>::new(a, b, -a * x - b * y, cc, dd, -cc * x - dd * y) * (scale / pc.z);
    let skew = Mat3::new(
        0.0, rotated.z, -rotated.y, -rotated.z, 0.0, rotated.x, rotated.y, -rotated.x, 0.0,
    );
    let jr = j * skew;
    let jo = j
        * cam.extrinsics.rotation.to_rotation_matrix().matrix()
        * pose.rotation.to_rotation_matrix().matrix();
    let start = l.starts[c];
    let mut cols = Vec::with_capacity(15);
    for k in 0..3 {
        cols.push((start + k, jr.column(k).into_owned()));
        cols.push((start + 3 + k, j.column(k).into_owned()));
        if s.fixed_offsets.is_none() {
            cols.push((l.offsets + o.device * 3 + k, jo.column(k).into_owned()));
        }
    }
    if s.cameras[c].known.is_none() {
        let pixel = i.distort_normalized(x, y);
        cols.push((
            start + 6,
            Vector2::new(pixel.x - i.cx, pixel.y - i.cy) * scale,
        ));
        let w = f64::from(i.size.width) * scale;
        cols.push((start + 7, Vector2::new(w, 0.0)));
        cols.push((start + 8, Vector2::new(0.0, w)));
        cols.push((
            start + 9,
            Vector2::new(i.fx * x * r2, i.fy * y * r2) * scale,
        ));
        cols.push((
            start + 10,
            Vector2::new(i.fx * x * r2 * r2, i.fy * y * r2 * r2) * scale,
        ));
    }
    let target = |t| {
        s.interpolate(o.device, t)
            .map(|p| p.position + p.rotation * e.offsets[o.device])
    };
    let velocity =
        (target(o.time + e.lags[c] + 0.001)? - target(o.time + e.lags[c] - 0.001)?) / 0.002;
    cols.push((l.lag(c), j * (cam.extrinsics.rotation * velocity)));
    Some((error(s, e, o)?, cols))
}

fn normal(
    s: &VrAnchoredCalibration,
    obs: &[Observation],
    l: &Layout,
    e: &Estimate,
    robust: bool,
    priors: bool,
) -> (DMatrix<f64>, DVector<f64>, f64, usize) {
    let mut h = DMatrix::zeros(l.n, l.n);
    let mut g = DVector::zeros(l.n);
    let mut sse = 0.0;
    let mut rows = 0;
    for o in obs {
        if let Some((r, j)) = derivatives(s, e, o, l) {
            let weight = if robust {
                (HUBER / r.norm().max(1e-12)).min(1.0)
            } else {
                1.0
            };
            sse += r.norm_squared();
            rows += 2;
            for (index, &(a, ja)) in j.iter().enumerate() {
                g[a] += weight * (ja.x * r.x + ja.y * r.y);
                for &(b, jb) in &j[..=index] {
                    let (row, col) = (a.max(b), a.min(b));
                    h.as_mut_slice()[row + col * l.n] += weight * (ja.x * jb.x + ja.y * jb.y);
                }
            }
        }
    }
    for row in 0..l.n {
        for col in 0..row {
            h[(col, row)] = h[(row, col)];
        }
    }
    if priors {
        for (c, cam) in s.cameras.iter().enumerate() {
            if cam.known.is_none() {
                let i = e.models[c].intrinsics;
                let start = l.starts[c];
                let w = f64::from(cam.size.width);
                for (index, r, j) in [
                    (start + 7, (i.cx - (w - 1.0) * 0.5) / (w * 0.05), 20.0),
                    (
                        start + 8,
                        (i.cy - (f64::from(cam.size.height) - 1.0) * 0.5) / (w * 0.05),
                        20.0,
                    ),
                    (start + 9, i.distortion.k1 / 0.5, 2.0),
                    (start + 10, i.distortion.k2 / 0.5, 2.0),
                ] {
                    h[(index, index)] += j * j;
                    g[index] += j * r;
                }
            }
        }
    }
    (h, g, sse, rows)
}

fn increment(s: &VrAnchoredCalibration, e: &Estimate, l: &Layout, step: &DVector<f64>) -> Estimate {
    let mut out = e.clone();
    for (c, cam) in s.cameras.iter().enumerate() {
        let a = l.starts[c];
        let m = &mut out.models[c];
        m.extrinsics.rotation =
            Quat::from_scaled_axis(Vec3::new(step[a], step[a + 1], step[a + 2]))
                * m.extrinsics.rotation;
        m.extrinsics.translation += Vec3::new(step[a + 3], step[a + 4], step[a + 5]);
        if cam.known.is_none() {
            m.intrinsics.fx *= step[a + 6].exp();
            m.intrinsics.fy = m.intrinsics.fx;
            m.intrinsics.cx += step[a + 7] * f64::from(cam.size.width);
            m.intrinsics.cy += step[a + 8] * f64::from(cam.size.width);
            m.intrinsics.distortion.k1 += step[a + 9];
            m.intrinsics.distortion.k2 += step[a + 10];
        }
        out.lags[c] = (out.lags[c] + step[l.lag(c)]).clamp(-LAG, LAG);
    }
    if s.fixed_offsets.is_none() {
        for d in 0..3 {
            for k in 0..3 {
                out.offsets[d][k] += step[l.offsets + 3 * d + k];
            }
        }
    }
    out
}

fn optimize(
    s: &VrAnchoredCalibration,
    obs: &[Observation],
    l: &Layout,
    e: &mut Estimate,
    iterations: usize,
    fixed_lags: &[usize],
    data_only: bool,
) -> bool {
    let mut damping = 1e-3;
    let objective = |estimate: &Estimate| {
        if data_only {
            data_cost(s, obs, estimate)
        } else {
            cost(s, obs, estimate)
        }
    };
    let mut old = objective(e);
    if !old.is_finite() {
        return false;
    }
    for _ in 0..iterations {
        let (mut h, mut g, _, _) = normal(s, obs, l, e, true, !data_only);
        if !h.iter().chain(g.iter()).all(|v| v.is_finite()) {
            return false;
        }
        for &c in fixed_lags {
            let k = l.lag(c);
            h.row_mut(k).fill(0.0);
            h.column_mut(k).fill(0.0);
            h[(k, k)] = 1.0;
            g[k] = 0.0;
        }
        if let Some(step) = h.clone().lu().solve(&(-&g))
            && step.iter().all(|v| v.is_finite())
            && step.amax() < 1e-6
        {
            return true;
        }
        for i in 0..l.n {
            h[(i, i)] += damping * h[(i, i)].max(1e-6);
        }
        let Some(step) = h.lu().solve(&(-g)) else {
            return false;
        };
        if !step.iter().all(|x| x.is_finite()) {
            return false;
        }
        let trial = increment(s, e, l, &step);
        let score = objective(&trial);
        if score < old
            && trial.models.iter().enumerate().all(|(c, m)| {
                s.cameras[c].known.is_some()
                    || (0.15 * f64::from(s.cameras[c].size.width)
                        ..5.0 * f64::from(s.cameras[c].size.width))
                        .contains(&m.intrinsics.fx)
            })
        {
            *e = trial;
            old = score;
            damping = (damping / 3.0).max(1e-10);
        } else {
            damping *= 10.0;
            if damping > 1e12 {
                return false;
            }
        }
    }
    false
}

fn physical(m: &CameraModel, unknown: bool) -> bool {
    let i = m.intrinsics;
    let w = f64::from(i.size.width);
    let h = f64::from(i.size.height);
    if crate::geometry::check_intrinsics(&i).is_err()
        || !m
            .extrinsics
            .translation
            .iter()
            .chain(m.extrinsics.rotation.coords.iter())
            .all(|v| v.is_finite())
        || (unknown
            && (!(0.25 * w..=3.0 * w).contains(&i.fx)
                || !(0.2 * w..=0.8 * w).contains(&i.cx)
                || !(0.1 * h..=0.9 * h).contains(&i.cy)))
    {
        return false;
    }
    // Verify inversion and radial monotonicity throughout the usable image.
    for a in 0..=8 {
        for b in 0..=8 {
            let pixel = Vector2::new(
                (w - 1.0) * f64::from(a) / 8.0,
                (h - 1.0) * f64::from(b) / 8.0,
            );
            let Some(p) = validation::undistort(&i, pixel) else {
                return false;
            };
            let r = p.norm_squared();
            let d = i.distortion;
            let radial_derivative =
                1.0 + 3.0 * d.k1 * r + 5.0 * d.k2 * r * r + 7.0 * d.k3 * r * r * r;
            if !radial_derivative.is_finite() || radial_derivative < 0.2 {
                return false;
            }
        }
    }
    true
}

fn initial(
    s: &VrAnchoredCalibration,
    c: usize,
    obs: &[Observation],
    lag: f64,
) -> Option<CameraModel> {
    let points: Vec<_> = obs
        .iter()
        .map(|o| {
            s.interpolate(o.device, o.time + lag).map(|p| {
                p.position + p.rotation * s.fixed_offsets.map_or(Vec3::zeros(), |v| v[o.device])
            })
        })
        .collect::<Option<_>>()?;
    let pixels: Vec<_> = obs
        .iter()
        .map(|o| {
            if let Some(i) = s.cameras[c].known {
                // DLT is a pinhole model; preserve supplied distortion in the
                // output, but remove it from correspondences before initialization.
                let p = validation::undistort(&i, o.pixel)?;
                Some(Vector2::new(i.fx * p.x + i.cx, i.fy * p.y + i.cy))
            } else {
                Some(o.pixel)
            }
        })
        .collect::<Option<_>>()?;
    let mut best: Option<(f64, CameraModel)> = None;
    // Fixed-seed sampling makes outliers and occasional swaps non-fatal.
    let mut seed = 0x9e3779b97f4a7c15_u64;
    for trial in 0..17 {
        let indices: Vec<_> = if trial == 0 {
            (0..obs.len()).collect()
        } else {
            let mut v = Vec::new();
            while v.len() < 12.min(obs.len()) {
                seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
                let k = (seed >> 32) as usize % obs.len();
                if !v.contains(&k) {
                    v.push(k);
                }
            }
            v
        };
        let pp: Vec<_> = indices.iter().map(|k| points[*k]).collect();
        let uv: Vec<_> = indices.iter().map(|k| pixels[*k]).collect();
        if let Some(m) = dlt(
            &pp,
            &uv,
            &vec![1.0; pp.len()],
            s.cameras[c].size,
            s.cameras[c].known,
        ) {
            let errs: Vec<_> = points
                .iter()
                .zip(obs)
                .map(|(p, o)| {
                    m.project(&Point3::from(*p))
                        .map_or(1e6, |x| (x - o.pixel).norm())
                })
                .collect();
            let score = percentile(&errs, 0.5);
            if best.as_ref().is_none_or(|b| score < b.0) {
                best = Some((score, m));
            }
        }
    }
    let (_, mut model) = best?;
    for _ in 0..3 {
        let weights: Vec<_> = points
            .iter()
            .zip(obs)
            .map(|(p, o)| {
                model.project(&Point3::from(*p)).map_or(0.0, |x| {
                    (12.0 * f64::from(s.cameras[c].size.height)
                        / 720.0
                        / (x - o.pixel).norm().max(1.0))
                    .min(1.0)
                    .powi(2)
                })
            })
            .collect();
        if let Some(m) = dlt(
            &points,
            &pixels,
            &weights,
            s.cameras[c].size,
            s.cameras[c].known,
        ) {
            model = m;
        }
    }
    Some(model)
}

// Normalized 3D/2D DLT and row-orthogonal RQ decomposition.
fn dlt(
    points: &[Vec3],
    pixels: &[Vector2<f64>],
    weights: &[f64],
    size: ImageSize,
    known: Option<Intrinsics>,
) -> Option<CameraModel> {
    if points.len() < 8 {
        return None;
    }
    let n = points.len() as f64;
    let center = points.iter().fold(Vec3::zeros(), |a, p| a + p) / n;
    let image = pixels.iter().fold(Vector2::zeros(), |a, p| a + p) / n;
    let s3 = 3.0_f64.sqrt()
        / (points
            .iter()
            .map(|p| (p - center).norm_squared())
            .sum::<f64>()
            / n)
            .sqrt();
    let s2 = 2.0_f64.sqrt()
        / (pixels
            .iter()
            .map(|p| (p - image).norm_squared())
            .sum::<f64>()
            / n)
            .sqrt();
    if !s3.is_finite() || !s2.is_finite() {
        return None;
    }
    let mut gram = SMatrix::<f64, 12, 12>::zeros();
    for ((p, q), weight) in points.iter().zip(pixels).zip(weights) {
        let p = (p - center) * s3;
        let q = (q - image) * s2;
        let x = [p.x, p.y, p.z, 1.0];
        let mut a = nalgebra::SVector::<f64, 12>::zeros();
        let mut b = a;
        for k in 0..4 {
            a[k] = -x[k];
            a[8 + k] = q.x * x[k];
            b[4 + k] = -x[k];
            b[8 + k] = q.y * x[k];
        }
        gram += (a * a.transpose() + b * b.transpose()) * *weight;
    }
    let eig = SymmetricEigen::new(gram);
    let k = (0..12).min_by(|&a, &b| eig.eigenvalues[a].total_cmp(&eig.eigenvalues[b]))?;
    let v = eig.eigenvectors.column(k);
    let mut t3 = Matrix4::identity() * s3;
    t3[(3, 3)] = 1.0;
    t3.fixed_view_mut::<3, 1>(0, 3).copy_from(&(-center * s3));
    let t2 = Mat3::new(
        1.0 / s2,
        0.0,
        image.x,
        0.0,
        1.0 / s2,
        image.y,
        0.0,
        0.0,
        1.0,
    );
    let mut projection = t2 * SMatrix::<f64, 3, 4>::from_row_slice(v.as_slice()) * t3;
    let mut m = projection.fixed_view::<3, 3>(0, 0).into_owned();
    if m.determinant() < 0.0 {
        projection = -projection;
        m = -m;
    }
    let scale = m.row(2).norm();
    if scale < 1e-12 {
        return None;
    }
    projection /= scale;
    m /= scale;
    let r3 = m.row(2).transpose();
    let cx = m.row(0).transpose().dot(&r3);
    let cy = m.row(1).transpose().dot(&r3);
    let y = m.row(1).transpose() - cy * r3;
    let fy = y.norm();
    if fy < 1e-9 {
        return None;
    }
    let r2 = y / fy;
    let x = m.row(0).transpose() - cx * r3 - m.row(0).transpose().dot(&r2) * r2;
    let fx = x.norm();
    if fx < 1e-9 {
        return None;
    }
    let f = (fx + fy) * 0.5;
    let i = known.unwrap_or(Intrinsics {
        size,
        fx: f,
        fy: f,
        cx,
        cy,
        distortion: Distortion::default(),
        revision: 1,
    });
    if known.is_none()
        && (i.fx < 0.15 * f64::from(size.width) || i.fx > 5.0 * f64::from(size.width))
    {
        return None;
    }
    let kinv = Mat3::new(
        1.0 / i.fx,
        0.0,
        -i.cx / i.fx,
        0.0,
        1.0 / i.fy,
        -i.cy / i.fy,
        0.0,
        0.0,
        1.0,
    );
    let a = kinv * m;
    let scale = 3.0 / a.svd(false, false).singular_values.sum();
    let rotation = nearest_rotation(a * scale).ok()?;
    let translation = kinv * projection.column(3) * scale;
    Some(CameraModel {
        intrinsics: i,
        extrinsics: Extrinsics {
            rotation,
            translation,
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::DeviceId;

    #[test]
    fn analytic_joint_jacobian_matches_numeric_spatial_and_time_derivatives() {
        for known in [false, true] {
            let mut s = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
            let intrinsics = Intrinsics {
                size: ImageSize {
                    width: 1280,
                    height: 720,
                },
                fx: 800.0,
                fy: 800.0,
                cx: 643.0,
                cy: 355.0,
                distortion: Distortion {
                    k1: -0.03,
                    k2: 0.01,
                    p1: if known { 0.002 } else { 0.0 },
                    p2: 0.0,
                    k3: 0.0,
                },
                revision: 1,
            };
            s.add_camera(
                CameraKey {
                    device: DeviceId::LOCAL,
                    index: 0,
                },
                1280,
                720,
                known.then_some(intrinsics),
            )
            .unwrap();
            for k in 0..50 {
                let t = f64::from(k) * 0.02;
                s.push_vr(&VrPoseSample {
                    device: VrDevice::Head,
                    received_at: HostTime::from_secs_f64(t),
                    pose: Pose3 {
                        position: Vec3::new(t.sin(), 0.3 * t, 0.5 * t.cos()),
                        rotation: Quat::from_euler_angles(0.2 * t, -0.3 * t, 0.4 * t),
                    },
                })
                .unwrap();
            }
            let e = Estimate {
                models: vec![CameraModel {
                    intrinsics,
                    extrinsics: Extrinsics {
                        rotation: Quat::from_euler_angles(0.05, -0.1, 0.02),
                        translation: Vec3::new(0.1, -0.2, 3.0),
                    },
                }],
                offsets: [Vec3::new(0.02, -0.03, 0.08); 3],
                lags: vec![0.045],
            };
            let o = Observation {
                camera: 0,
                device: 0,
                time: 0.412,
                pixel: Vector2::new(600.0, 300.0),
            };
            let l = Layout::new(&s);
            let (_, cols) = derivatives(&s, &e, &o, &l).unwrap();
            for (index, analytic) in cols {
                let eps = if index == l.lag(0) { 0.001 } else { 1e-6 };
                let mut step = DVector::zeros(l.n);
                step[index] = eps;
                let plus = error(&s, &increment(&s, &e, &l, &step), &o).unwrap();
                let minus = error(&s, &increment(&s, &e, &l, &(-step)), &o).unwrap();
                let numeric = (plus - minus) / (2.0 * eps);
                assert!((analytic - numeric).norm() < 1e-4, "column {index}");
            }
            let (data_h, _, sse, rows) = normal(&s, &[o], &l, &e, false, false);
            let (prior_h, _, _, _) = normal(&s, &[o], &l, &e, false, true);
            assert_eq!(rows, 2);
            if known {
                assert_eq!(data_h, prior_h);
            } else {
                assert!((prior_h[(6 + 1, 6 + 1)] - data_h[(6 + 1, 6 + 1)] - 400.0).abs() < 1e-8);
                assert!((prior_h[(9, 9)] - data_h[(9, 9)] - 4.0).abs() < 1e-8);
            }
            let r = error(&s, &e, &o).unwrap();
            let doubled = Observation {
                pixel: o.pixel - r,
                ..o
            };
            let (same_h, _, double_sse, _) = normal(&s, &[doubled], &l, &e, false, false);
            assert_eq!(same_h, data_h);
            assert!((double_sse / sse - 4.0).abs() < 1e-10);
            // 1080p data must give the same information in relative parameter
            // units, while pixel-valued std is converted back by f/width.
            s.cameras[0].size = ImageSize {
                width: 1920,
                height: 1080,
            };
            let mut scaled = e.clone();
            let i = &mut scaled.models[0].intrinsics;
            i.size = s.cameras[0].size;
            i.fx *= 1.5;
            i.fy *= 1.5;
            i.cx *= 1.5;
            i.cy *= 1.5;
            let scaled_o = Observation {
                pixel: o.pixel * 1.5,
                ..o
            };
            let (scaled_h, _, scaled_sse, _) = normal(&s, &[scaled_o], &l, &scaled, false, false);
            assert!((scaled_h - data_h).amax() < 1e-6);
            assert!((scaled_sse - sse).abs() < 1e-8);
        }
    }

    #[test]
    fn known_intrinsics_do_not_inherit_unknown_camera_priors() {
        let model = CameraModel {
            intrinsics: Intrinsics {
                size: ImageSize {
                    width: 1280,
                    height: 720,
                },
                fx: 7680.0,
                fy: 7600.0,
                cx: 100.0,
                cy: 70.0,
                distortion: Distortion::default(),
                revision: 1,
            },
            extrinsics: Extrinsics::identity(),
        };
        assert!(physical(&model, false));
        assert!(!physical(&model, true));
        let mut invalid = model;
        invalid.intrinsics.distortion.k1 = f64::NAN;
        assert!(!physical(&invalid, false));
    }

    #[test]
    fn known_distortion_is_removed_before_dlt_and_rq_has_correct_signs() {
        for image_scale in [1.0, 1.5] {
            let size = ImageSize {
                width: (1280.0 * image_scale) as u32,
                height: (720.0 * image_scale) as u32,
            };
            let i = Intrinsics {
                size,
                fx: 630.0 * image_scale,
                fy: 650.0 * image_scale,
                cx: 640.0 * image_scale,
                cy: 360.0 * image_scale,
                distortion: Distortion {
                    k1: -0.24,
                    k2: 0.08,
                    p1: 0.003,
                    p2: -0.002,
                    k3: 0.0,
                },
                revision: 2,
            };
            let truth = CameraModel {
                intrinsics: i,
                extrinsics: Extrinsics {
                    rotation: Quat::from_euler_angles(0.05, -0.1, 0.02),
                    translation: Vec3::new(-20.0, 10.0, 3.0),
                },
            };
            let mut s = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
            s.add_camera(
                CameraKey {
                    device: DeviceId::LOCAL,
                    index: 0,
                },
                size.width,
                size.height,
                Some(i),
            )
            .unwrap();
            let mut obs = Vec::new();
            let mut points = Vec::new();
            for n in 0..125 {
                // Noncoplanar grid away from the world origin tests centering.
                let pc = Vec3::new(
                    (n % 5) as f64 * 0.7 - 1.4,
                    ((n / 5) % 5) as f64 * 0.4 - 0.8,
                    2.0 + (n / 25) as f64 * 0.5,
                );
                let p = truth.extrinsics.camera_to_world(&Point3::from(pc));
                let time = n as f64 * 0.02;
                s.push_vr(&VrPoseSample {
                    device: VrDevice::Head,
                    received_at: HostTime::from_secs_f64(time),
                    pose: Pose3 {
                        position: p.coords,
                        rotation: Quat::identity(),
                    },
                })
                .unwrap();
                points.push(p.coords);
                obs.push(Observation {
                    camera: 0,
                    device: 0,
                    time,
                    pixel: truth.project(&p).unwrap(),
                });
            }
            let raw_pixels: Vec<_> = obs.iter().map(|o| o.pixel).collect();
            let old = dlt(
                &points,
                &raw_pixels,
                &vec![1.0; points.len()],
                size,
                Some(i),
            )
            .unwrap();
            let fixed = initial(&s, 0, &obs, 0.0).unwrap();
            let rms = |m: CameraModel| {
                (points
                    .iter()
                    .zip(&obs)
                    .map(|(p, o)| (m.project(&Point3::from(*p)).unwrap() - o.pixel).norm_squared())
                    .sum::<f64>()
                    / points.len() as f64)
                    .sqrt()
                    / image_scale
            };
            eprintln!(
                "synthetic known wide-angle DLT: raw_rms_720p={:.6}, corrected_rms_720p={:.9}",
                rms(old),
                rms(fixed)
            );
            assert!(rms(old) > 1.0);
            assert!(rms(fixed) < 1e-6);
            assert_eq!(fixed.intrinsics, i);
            assert!(
                fixed
                    .extrinsics
                    .rotation
                    .angle_to(&truth.extrinsics.rotation)
                    < 1e-8
            );
            assert!((fixed.extrinsics.center() - truth.extrinsics.center()).norm() < 1e-7);
            assert!(
                (fixed
                    .extrinsics
                    .rotation
                    .to_rotation_matrix()
                    .matrix()
                    .determinant()
                    - 1.0)
                    .abs()
                    < 1e-12
            );
            assert!(
                points
                    .iter()
                    .all(|p| fixed.extrinsics.world_to_camera(&Point3::from(*p)).z > 0.0)
            );
        }
    }
}
