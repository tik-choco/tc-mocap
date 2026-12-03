//! Experimental metric world-to-VR alignment; never enables output itself.
//!
//! Fits `R * camera_point + t = device_position(time + lag) + Q * local_offset`.
//! Positive lag means VR reception is later than the corresponding camera time.
//! All three devices and a stable ear midpoint are required. Camera input must be
//! independent of VR constraints, predicted joints and any previous alignment.
//! Full SO(3) is fitted; the shared +Y gravity assumption is checked afterwards.

use crate::vr_alignment::{RigidTransform, estimate_rigid_transform};
use mocap_core::{HostTime, Joint, Mat3, Point3, Pose3, Quat, Vec3, VrDevice, VrPoseSample};
use nalgebra::{SMatrix, SVector};
use serde::{Deserialize, Serialize};

type Normal = SMatrix<f64, 15, 15>;
type Delta = SVector<f64, 15>;
const MAX_CAMERA: usize = 3000;
const MAX_VR: usize = 18000;
const LAG_BOUND: f64 = 0.2;
const GAP: f64 = 0.08;
const TIME_DIFFERENCE: f64 = 0.001;
const HUBER: f64 = 0.04;
const OUTLIER: f64 = 0.15;

/// Initial design gates, not measured real-world accuracy guarantees.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct AutoAlignConfig {
    pub min_confidence: f32,
    pub min_samples_per_device: usize,
    pub min_duration_s: f64,
    pub min_motion_std_m: f64,
    /// Smallest singular value of centred device rotation matrices.
    pub min_rotation_diversity: f64,
    /// Smallest/largest singular value of the column-normalised joint Jacobian.
    pub min_condition_ratio: f64,
    pub min_time_information_m_s: f64,
    pub max_validation_rms_m: f64,
    pub max_validation_error_m: f64,
    pub min_inlier_fraction: f64,
    pub max_head_offset_m: f64,
    pub max_wrist_offset_m: f64,
    pub max_tilt_deg: f64,
    pub max_scale_error: f64,
}

impl Default for AutoAlignConfig {
    fn default() -> Self {
        Self {
            min_confidence: 0.65,
            min_samples_per_device: 40,
            min_duration_s: 8.0,
            min_motion_std_m: 0.04,
            min_rotation_diversity: 0.12,
            min_condition_ratio: 0.01,
            min_time_information_m_s: 0.08,
            max_validation_rms_m: 0.05,
            max_validation_error_m: 0.10,
            min_inlier_fraction: 0.85,
            max_head_offset_m: 0.20,
            max_wrist_offset_m: 0.15,
            max_tilt_deg: 5.0,
            max_scale_error: 0.05,
        }
    }
}

/// Coordinate-free UI hint; `Ready` means ready to attempt solving, not accepted.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AutoAlignHint {
    CollectMore,
    MoveArmsWider,
    TurnAround,
    RaiseHands,
    StepSideways,
    Ready,
}

/// Aggregate diagnostics only; array device order is head, left wrist, right wrist.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoAlignProgress {
    pub samples_used: [usize; 3],
    pub duration_s: f64,
    /// Pooled, per-device-centred temporal standard deviations, not body width.
    pub motion_std_xyz_m: [f64; 3],
    pub motion_principal_std_m: [f64; 3],
    pub rotation_diversity: [f64; 3],
    /// Geometry proxy only; solve reports the joint space/time conditioning.
    pub motion_condition_ratio: f64,
    pub hint: AutoAlignHint,
}

/// Refusals carry no positions, poses or other input data.
#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum AutoAlignError {
    #[error("invalid automatic alignment configuration")]
    InvalidConfig,
    #[error("invalid automatic alignment sample")]
    InvalidSample,
    #[error("timestamps must increase within each stream")]
    NonMonotonicTime,
    #[error("collection capacity or 120-second duration exceeded; start a new session")]
    Capacity,
    #[error("insufficient independent, time-overlapping samples")]
    InsufficientSamples,
    #[error("insufficient temporal translation")]
    InsufficientTranslation,
    #[error("motion is planar or collinear")]
    PlanarOrCollinear,
    #[error("head rotation does not identify its offset")]
    HeadRotation,
    #[error("left wrist rotation does not identify its offset")]
    LeftWristRotation,
    #[error("right wrist rotation does not identify its offset")]
    RightWristRotation,
    #[error("spatial transform and local offsets are not jointly observable")]
    UnobservableSpatial,
    #[error("alignment numerical solver failed")]
    NumericalFailure,
}

/// Specific acceptance failures. Every listed failure forces `passed = false`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum AutoAlignGate {
    OptimizerNotConverged,
    Conditioning,
    YawAmbiguous,
    TimeUnobservable,
    TimeAmbiguous,
    TimeAtBoundary,
    OffsetMagnitude,
    GravityTilt,
    ScaleMismatch,
    TrainingResidual,
    ValidationResidual,
    TooManyOutliers,
    InlierMotion,
}

/// Residual statistics preserve both raw errors and explicitly rejected outliers.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoAlignResiduals {
    pub samples: [usize; 3],
    pub inliers: [usize; 3],
    pub rms_m: f64,
    pub max_error_m: f64,
    pub all_rms_m: f64,
    pub all_max_error_m: f64,
    pub device_rms_m: [f64; 3],
}

/// Sensitive calibration result, for explicit local storage, never normal logs.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct AutoAlignReport {
    #[serde(default)]
    pub vr_source: crate::profile::VrSource,
    pub world_to_vr: RigidTransform,
    /// Local RH offsets, ordered head, left wrist, right wrist; metres.
    pub offsets_m: [Vec3; 3],
    pub time_offset_s: f64,
    pub training: AutoAlignResiduals,
    /// Later time block, never used for fitting, lag selection or outlier refitting.
    pub validation: AutoAlignResiduals,
    pub conditioning_ratio: f64,
    /// Time derivative after projecting out all 15 spatial parameter columns.
    pub time_information_m_s: f64,
    /// Relative robust loss increase at the best alternative >= 40 ms away.
    pub time_alternative_loss_ratio: f64,
    pub gravity_tilt_deg: f64,
    /// Fixed-offset diagnostic only; never applied to the returned transform.
    pub scale_diagnostic: f64,
    pub training_progress: AutoAlignProgress,
    pub failed_gates: Vec<AutoAlignGate>,
    pub passed: bool,
}

#[derive(Clone, Copy)]
struct CameraFrame {
    time: HostTime,
    points: [Option<Point3>; 3],
}

#[derive(Clone, Copy)]
struct Pair {
    time: HostTime,
    device: usize,
    camera: Point3,
    vr: Pose3,
}

#[derive(Clone)]
struct Estimate {
    transform: RigidTransform,
    offsets: [Vec3; 3],
    converged: bool,
}

/// Bounded, in-memory collection. Recreate on recenter, epoch or person changes.
pub struct AutoAlignment {
    config: AutoAlignConfig,
    camera: Vec<CameraFrame>,
    vr: [Vec<VrPoseSample>; 3],
}

impl AutoAlignment {
    /// Validate design gates before accepting samples.
    pub fn new(config: AutoAlignConfig) -> Result<Self, AutoAlignError> {
        let positive = [
            config.min_duration_s,
            config.min_motion_std_m,
            config.min_rotation_diversity,
            config.min_condition_ratio,
            config.min_time_information_m_s,
            config.max_validation_rms_m,
            config.max_validation_error_m,
            config.max_head_offset_m,
            config.max_wrist_offset_m,
            config.max_tilt_deg,
            config.max_scale_error,
        ];
        if positive.iter().any(|v| !v.is_finite() || *v <= 0.0)
            || !config.min_confidence.is_finite()
            || !(0.0..=1.0).contains(&config.min_confidence)
            || !config.min_inlier_fraction.is_finite()
            || !(0.5..=1.0).contains(&config.min_inlier_fraction)
            || !(10..=MAX_CAMERA / 4).contains(&config.min_samples_per_device)
            || config.min_duration_s > 100.0
            || config.max_validation_error_m >= OUTLIER
            || config.max_validation_rms_m > config.max_validation_error_m
            || config.min_condition_ratio > 1.0
        {
            return Err(AutoAlignError::InvalidConfig);
        }
        Ok(Self {
            config,
            camera: Vec::new(),
            vr: std::array::from_fn(|_| Vec::new()),
        })
    }

    /// Feed observed multi-view joints; absent/low-confidence points stay absent.
    /// Shoulders validate anatomy only. The head point is always the ear midpoint.
    pub fn push_camera(
        &mut self,
        time: HostTime,
        joints: &[(Joint, Point3, f32)],
    ) -> Result<(), AutoAlignError> {
        check_time(
            time,
            self.camera.first().map(|x| x.time),
            self.camera.last().map(|x| x.time),
            self.camera.len(),
            MAX_CAMERA,
        )?;
        let mut points = [None; mocap_core::JOINT_COUNT];
        let mut seen = [false; mocap_core::JOINT_COUNT];
        for &(joint, point, confidence) in joints {
            if seen[joint.index()]
                || !valid_vector(point.coords)
                || !confidence.is_finite()
                || !(0.0..=1.0).contains(&confidence)
            {
                return Err(AutoAlignError::InvalidSample);
            }
            seen[joint.index()] = true;
            if confidence >= self.config.min_confidence {
                points[joint.index()] = Some(point);
            }
        }
        let get = |j: Joint| points[j.index()];
        let shoulders = get(Joint::LeftShoulder)
            .zip(get(Joint::RightShoulder))
            .filter(|(a, b)| (0.18..=0.65).contains(&(a - b).norm()));
        let head = shoulders.and_then(|(a, b)| {
            get(Joint::LeftEar)
                .zip(get(Joint::RightEar))
                .filter(|(l, r)| {
                    (0.08..=0.26).contains(&(l - r).norm())
                        && (0.12..=0.55)
                            .contains(&((l.coords + r.coords - a.coords - b.coords) * 0.5).norm())
                })
                .map(|(l, r)| Point3::from((l.coords + r.coords) * 0.5))
        });
        let wrist = |shoulder, elbow, wrist| {
            shoulders?;
            let (s, e, w) = (get(shoulder)?, get(elbow)?, get(wrist)?);
            ((0.10..=0.55).contains(&(s - e).norm())
                && (0.10..=0.55).contains(&(e - w).norm())
                && (s - w).norm() <= 1.0)
                .then_some(w)
        };
        self.camera.push(CameraFrame {
            time,
            points: [
                head,
                wrist(Joint::LeftShoulder, Joint::LeftElbow, Joint::LeftWrist),
                wrist(Joint::RightShoulder, Joint::RightElbow, Joint::RightWrist),
            ],
        });
        Ok(())
    }

    /// Feed RH VR poses at host receive time; no extrapolation is performed.
    pub fn push_vr(&mut self, sample: &VrPoseSample) -> Result<(), AutoAlignError> {
        let stream = &mut self.vr[device_index(sample.device)];
        check_time(
            sample.received_at,
            stream.first().map(|s| s.received_at),
            stream.last().map(|s| s.received_at),
            stream.len(),
            MAX_VR,
        )?;
        if !valid_vector(sample.pose.position)
            || !sample.pose.rotation.coords.iter().all(|x| x.is_finite())
            || (sample.pose.rotation.norm() - 1.0).abs() > 1e-6
        {
            return Err(AutoAlignError::InvalidSample);
        }
        stream.push(*sample);
        Ok(())
    }

    /// Cheap collection diagnostics, not a solve or permission to enable OSC.
    pub fn progress(&self) -> AutoAlignProgress {
        let mut p = progress(&self.pairs(&self.camera, 0.0), self.config);
        if p.duration_s < self.config.min_duration_s {
            p.hint = AutoAlignHint::CollectMore;
        }
        p
    }

    /// Fit the early time block and validate an untouched later block.
    /// Numerical/coverage failures return errors; quality failures return a failed report.
    pub fn solve(&self) -> Result<AutoAlignReport, AutoAlignError> {
        // Fix support before searching: every candidate sees exactly the same points.
        let supported: Vec<_> = self
            .camera
            .iter()
            .map(|f| CameraFrame {
                time: f.time,
                points: std::array::from_fn(|d| f.points[d].filter(|_| self.supports(d, f.time))),
            })
            .filter(|f| f.points.iter().any(Option::is_some))
            .collect();
        let first = supported
            .first()
            .ok_or(AutoAlignError::InsufficientSamples)?
            .time;
        let last = supported
            .last()
            .ok_or(AutoAlignError::InsufficientSamples)?
            .time;
        if seconds(last, first) < self.config.min_duration_s {
            return Err(AutoAlignError::InsufficientSamples);
        }
        let split = seconds(last, first) * 0.7;
        // Disjoint VR interpolation endpoints even at opposite lag search bounds.
        let margin = LAG_BOUND + GAP + TIME_DIFFERENCE;
        let train: Vec<_> = supported
            .iter()
            .copied()
            .filter(|f| seconds(f.time, first) <= split - margin)
            .collect();
        let validation: Vec<_> = supported
            .iter()
            .copied()
            .filter(|f| seconds(f.time, first) >= split + margin)
            .collect();
        let train_pairs = self.pairs(&train, 0.0);
        let training_progress = progress(&train_pairs, self.config);
        check_coverage(&training_progress, self.config)?;
        check_counts(
            &self.pairs(&validation, 0.0),
            self.config.min_samples_per_device,
        )?;
        // Bound optimisation work independently of capture rate. Split is by time,
        // thinning is only within the training block, never across validation.
        let stride = train.len().div_ceil(240);
        let fit_frames: Vec<_> = train.iter().step_by(stride).copied().collect();
        let mut candidates = Vec::new();
        for i in -10..=10 {
            let lag = f64::from(i) * 0.02;
            let pairs = self.pairs(&fit_frames, lag);
            let estimate = fit(&pairs, None)?;
            candidates.push((loss(&pairs, &estimate), lag, estimate));
        }
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        let coarse_lag = candidates[0].1;
        for i in -9..=9 {
            let lag = coarse_lag + f64::from(i) * 0.002;
            if lag.abs() > LAG_BOUND {
                continue;
            }
            let pairs = self.pairs(&fit_frames, lag);
            let estimate = fit(&pairs, Some(candidates[0].2.clone()))?;
            candidates.push((loss(&pairs, &estimate), lag, estimate));
        }
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        let (best_loss, lag, initial) = &candidates[0];
        let alternative = candidates
            .iter()
            .filter(|c| (c.1 - lag).abs() >= 0.0399)
            .map(|c| c.0)
            .fold(f64::MAX, f64::min);
        let alternative_ratio = (alternative - best_loss).max(0.0) / best_loss.max(1e-8);
        let train_pairs = self.pairs(&train, *lag);
        let estimate = fit(&train_pairs, Some(initial.clone()))?;
        // Remove gross mismatches on TRAINING only, with the fixed metre threshold.
        let inliers: Vec<_> = train_pairs
            .iter()
            .copied()
            .filter(|p| residual(p, &estimate).norm() <= OUTLIER)
            .collect();
        check_counts(&inliers, self.config.min_samples_per_device)?;
        let estimate = fit(&inliers, Some(estimate))?;
        let inliers: Vec<_> = inliers
            .into_iter()
            .filter(|p| residual(p, &estimate).norm() <= OUTLIER)
            .collect();
        check_counts(&inliers, self.config.min_samples_per_device)?;
        // A local Jacobian alone cannot exclude a distant orientation solution.
        // Probe three additional yaw basins; refuse if another basin fits as well.
        let mut yaw_ambiguous = false;
        for yaw in [90.0_f64, 180.0, 270.0] {
            let mut seed = estimate.clone();
            seed.transform.rotation =
                Quat::from_axis_angle(&Vec3::y_axis(), yaw.to_radians()) * seed.transform.rotation;
            seed.offsets = [Vec3::zeros(); 3];
            let alternative = fit(&inliers, Some(seed))?;
            if alternative
                .transform
                .rotation
                .angle_to(&estimate.transform.rotation)
                > 20.0_f64.to_radians()
                && loss(&inliers, &alternative) <= loss(&inliers, &estimate) * 1.03 + 1e-8
            {
                yaw_ambiguous = true;
            }
        }
        let training = statistics(&train_pairs, &estimate);
        let validation = statistics(&self.pairs(&validation, *lag), &estimate);
        let (conditioning_ratio, time_information_m_s) =
            self.conditioning(&inliers, &estimate, *lag)?;
        let gravity_tilt_deg = (estimate.transform.rotation * Vec3::y())
            .dot(&Vec3::y())
            .clamp(-1.0, 1.0)
            .acos()
            .to_degrees();
        let scale_diagnostic = scale(&inliers, &estimate);
        let mut failed_gates = Vec::new();
        let mut gate = |failed, reason| {
            if failed {
                failed_gates.push(reason);
            }
        };
        gate(!estimate.converged, AutoAlignGate::OptimizerNotConverged);
        gate(
            conditioning_ratio < self.config.min_condition_ratio,
            AutoAlignGate::Conditioning,
        );
        gate(yaw_ambiguous, AutoAlignGate::YawAmbiguous);
        gate(
            time_information_m_s < self.config.min_time_information_m_s,
            AutoAlignGate::TimeUnobservable,
        );
        gate(alternative_ratio < 0.03, AutoAlignGate::TimeAmbiguous);
        gate(
            lag.abs() >= LAG_BOUND - 0.004,
            AutoAlignGate::TimeAtBoundary,
        );
        gate(
            estimate.offsets.iter().enumerate().any(|(d, o)| {
                o.norm()
                    > if d == 0 {
                        self.config.max_head_offset_m
                    } else {
                        self.config.max_wrist_offset_m
                    }
            }),
            AutoAlignGate::OffsetMagnitude,
        );
        gate(
            gravity_tilt_deg > self.config.max_tilt_deg,
            AutoAlignGate::GravityTilt,
        );
        gate(
            (scale_diagnostic - 1.0).abs() > self.config.max_scale_error,
            AutoAlignGate::ScaleMismatch,
        );
        gate(
            bad_residual(&training, self.config),
            AutoAlignGate::TrainingResidual,
        );
        gate(
            bad_residual(&validation, self.config),
            AutoAlignGate::ValidationResidual,
        );
        gate(
            [&training, &validation].iter().any(|s| {
                (0..3).any(|d| {
                    s.inliers[d] < self.config.min_samples_per_device
                        || (s.inliers[d] as f64)
                            < s.samples[d] as f64 * self.config.min_inlier_fraction
                })
            }),
            AutoAlignGate::TooManyOutliers,
        );
        gate(
            check_coverage(&progress(&inliers, self.config), self.config).is_err(),
            AutoAlignGate::InlierMotion,
        );
        Ok(AutoAlignReport {
            vr_source: Default::default(),
            world_to_vr: estimate.transform,
            offsets_m: estimate.offsets,
            time_offset_s: *lag,
            training,
            validation,
            conditioning_ratio,
            time_information_m_s,
            time_alternative_loss_ratio: alternative_ratio,
            gravity_tilt_deg,
            scale_diagnostic,
            training_progress,
            passed: failed_gates.is_empty(),
            failed_gates,
        })
    }

    fn supports(&self, device: usize, time: HostTime) -> bool {
        let stream = &self.vr[device];
        let lo = shifted(time, -LAG_BOUND - TIME_DIFFERENCE);
        let hi = shifted(time, LAG_BOUND + TIME_DIFFERENCE);
        let start = stream.partition_point(|s| s.received_at.0 < lo);
        let end = stream.partition_point(|s| s.received_at.0 <= hi);
        start > 0
            && end < stream.len()
            && stream[start - 1..=end]
                .windows(2)
                .all(|w| seconds(w[1].received_at, w[0].received_at) <= GAP)
    }

    fn interpolate(&self, device: usize, time: HostTime, lag: f64) -> Option<Pose3> {
        let stream = &self.vr[device];
        let time = shifted(time, lag);
        let upper = stream.partition_point(|s| s.received_at.0 <= time);
        let a = stream.get(upper.checked_sub(1)?)?;
        let b = stream.get(upper)?;
        let dt = seconds(b.received_at, a.received_at);
        if dt > GAP {
            return None;
        }
        let u = seconds(HostTime(time), a.received_at) / dt;
        Some(Pose3 {
            position: a.pose.position.lerp(&b.pose.position, u),
            rotation: a.pose.rotation.slerp(&b.pose.rotation, u),
        })
    }

    fn pairs(&self, frames: &[CameraFrame], lag: f64) -> Vec<Pair> {
        frames
            .iter()
            .flat_map(|f| {
                (0..3).filter_map(move |device| {
                    Some(Pair {
                        time: f.time,
                        device,
                        camera: f.points[device]?,
                        vr: self.interpolate(device, f.time, lag)?,
                    })
                })
            })
            .collect()
    }

    fn conditioning(
        &self,
        pairs: &[Pair],
        estimate: &Estimate,
        lag: f64,
    ) -> Result<(f64, f64), AutoAlignError> {
        let mut h = SMatrix::<f64, 16, 16>::zeros();
        for p in pairs {
            let j = jacobian(p, estimate);
            let a = self
                .interpolate(p.device, p.time, lag - TIME_DIFFERENCE)
                .ok_or(AutoAlignError::NumericalFailure)?;
            let b = self
                .interpolate(p.device, p.time, lag + TIME_DIFFERENCE)
                .ok_or(AutoAlignError::NumericalFailure)?;
            let velocity = (b.position + b.rotation * estimate.offsets[p.device]
                - a.position
                - a.rotation * estimate.offsets[p.device])
                / (2.0 * TIME_DIFFERENCE);
            let mut full = SMatrix::<f64, 3, 16>::zeros();
            full.fixed_view_mut::<3, 15>(0, 0).copy_from(&j);
            full.column_mut(15).copy_from(&(-velocity));
            h += full.transpose() * full * weight(residual(p, estimate).norm());
        }
        h /= pairs.len() as f64;
        let spatial = h.fixed_view::<15, 15>(0, 0).into_owned();
        let cross = h.fixed_view::<15, 1>(0, 15).into_owned();
        let projected = spatial
            .lu()
            .solve(&cross)
            .ok_or(AutoAlignError::UnobservableSpatial)?;
        let time_info = (h[(15, 15)] - cross.dot(&projected)).max(0.0).sqrt();
        let norms = SVector::<f64, 16>::from_fn(|i, _| h[(i, i)].max(1e-15).sqrt());
        for i in 0..16 {
            for j in 0..16 {
                h[(i, j)] /= norms[i] * norms[j];
            }
        }
        let values = h.symmetric_eigen().eigenvalues;
        let ratio = (values.min().max(0.0) / values.max().max(1e-15)).sqrt();
        if !ratio.is_finite() || !time_info.is_finite() {
            return Err(AutoAlignError::NumericalFailure);
        }
        Ok((ratio, time_info))
    }
}

fn device_index(device: VrDevice) -> usize {
    match device {
        VrDevice::Head => 0,
        VrDevice::LeftWrist => 1,
        VrDevice::RightWrist => 2,
    }
}

fn valid_vector(v: Vec3) -> bool {
    v.iter().all(|x| x.is_finite() && x.abs() <= 100.0)
}
fn seconds(a: HostTime, b: HostTime) -> f64 {
    (i128::from(a.0) - i128::from(b.0)) as f64 * 1e-9
}
fn shifted(time: HostTime, lag: f64) -> i64 {
    time.0.saturating_add((lag * 1e9).round() as i64)
}

fn check_time(
    time: HostTime,
    first: Option<HostTime>,
    last: Option<HostTime>,
    len: usize,
    max: usize,
) -> Result<(), AutoAlignError> {
    if time.0 < 0 {
        return Err(AutoAlignError::InvalidSample);
    }
    if last.is_some_and(|last| time <= last) {
        return Err(AutoAlignError::NonMonotonicTime);
    }
    if len >= max || first.is_some_and(|first| seconds(time, first) > 120.0) {
        return Err(AutoAlignError::Capacity);
    }
    Ok(())
}

fn progress(pairs: &[Pair], config: AutoAlignConfig) -> AutoAlignProgress {
    let counts = std::array::from_fn(|d| pairs.iter().filter(|p| p.device == d).count());
    let mut covariance = Mat3::zeros();
    let rotation_diversity = std::array::from_fn(|d| {
        if counts[d] < 2 {
            return 0.0;
        }
        let n = counts[d] as f64;
        let samples: Vec<_> = pairs.iter().filter(|p| p.device == d).collect();
        let center = samples
            .iter()
            .fold(Vec3::zeros(), |a, p| a + p.camera.coords)
            / n;
        let rotation_mean = samples.iter().fold(Mat3::zeros(), |a, p| {
            a + p.vr.rotation.to_rotation_matrix().matrix()
        }) / n;
        let mut rotation_cov = Mat3::zeros();
        for p in samples {
            let delta = p.camera.coords - center;
            covariance += delta * delta.transpose();
            let q = p.vr.rotation.to_rotation_matrix().matrix() - rotation_mean;
            rotation_cov += q.transpose() * q / n;
        }
        rotation_cov
            .symmetric_eigen()
            .eigenvalues
            .min()
            .max(0.0)
            .sqrt()
    });
    covariance /= pairs.len().max(1) as f64;
    let motion_std_xyz_m = std::array::from_fn(|i| covariance[(i, i)].max(0.0).sqrt());
    let eigen = covariance.symmetric_eigen().eigenvalues;
    let mut principal = [
        eigen.x.max(0.0).sqrt(),
        eigen.y.max(0.0).sqrt(),
        eigen.z.max(0.0).sqrt(),
    ];
    principal.sort_by(|a, b| b.total_cmp(a));
    let hint = if counts.iter().any(|n| *n < config.min_samples_per_device) {
        AutoAlignHint::CollectMore
    } else if rotation_diversity
        .iter()
        .any(|r| *r < config.min_rotation_diversity)
    {
        AutoAlignHint::TurnAround
    } else if motion_std_xyz_m[1] < config.min_motion_std_m {
        AutoAlignHint::RaiseHands
    } else if motion_std_xyz_m[0] < config.min_motion_std_m {
        AutoAlignHint::StepSideways
    } else if principal[2] < config.min_motion_std_m {
        AutoAlignHint::MoveArmsWider
    } else {
        AutoAlignHint::Ready
    };
    AutoAlignProgress {
        samples_used: counts,
        duration_s: pairs
            .first()
            .zip(pairs.last())
            .map_or(0.0, |(a, b)| seconds(b.time, a.time)),
        motion_std_xyz_m,
        motion_principal_std_m: principal,
        rotation_diversity,
        motion_condition_ratio: principal[2] / principal[0].max(1e-12),
        hint,
    }
}

fn check_counts(pairs: &[Pair], minimum: usize) -> Result<(), AutoAlignError> {
    if (0..3).any(|d| pairs.iter().filter(|p| p.device == d).count() < minimum) {
        Err(AutoAlignError::InsufficientSamples)
    } else {
        Ok(())
    }
}

fn check_coverage(p: &AutoAlignProgress, c: AutoAlignConfig) -> Result<(), AutoAlignError> {
    if p.samples_used.iter().any(|n| *n < c.min_samples_per_device) {
        return Err(AutoAlignError::InsufficientSamples);
    }
    if p.motion_principal_std_m[0] < c.min_motion_std_m * 2.0 {
        return Err(AutoAlignError::InsufficientTranslation);
    }
    if p.motion_principal_std_m[2] < c.min_motion_std_m || p.motion_condition_ratio < 0.08 {
        return Err(AutoAlignError::PlanarOrCollinear);
    }
    for (d, error) in [
        AutoAlignError::HeadRotation,
        AutoAlignError::LeftWristRotation,
        AutoAlignError::RightWristRotation,
    ]
    .into_iter()
    .enumerate()
    {
        if p.rotation_diversity[d] < c.min_rotation_diversity {
            return Err(error);
        }
    }
    Ok(())
}

fn residual(p: &Pair, e: &Estimate) -> Vec3 {
    e.transform.rotation * p.camera.coords + e.transform.translation
        - p.vr.position
        - p.vr.rotation * e.offsets[p.device]
}

fn jacobian(p: &Pair, e: &Estimate) -> SMatrix<f64, 3, 15> {
    let v = e.transform.rotation * p.camera.coords;
    let mut j = SMatrix::<f64, 3, 15>::zeros();
    j.fixed_view_mut::<3, 3>(0, 0)
        .copy_from(&Mat3::new(0.0, v.z, -v.y, -v.z, 0.0, v.x, v.y, -v.x, 0.0));
    j.fixed_view_mut::<3, 3>(0, 3).copy_from(&Mat3::identity());
    j.fixed_view_mut::<3, 3>(0, 6 + p.device * 3)
        .copy_from(&(-p.vr.rotation.to_rotation_matrix().matrix()));
    j
}

fn weight(r: f64) -> f64 {
    if r <= HUBER { 1.0 } else { HUBER / r }
}
fn loss(pairs: &[Pair], e: &Estimate) -> f64 {
    pairs
        .iter()
        .map(|p| {
            let r = residual(p, e).norm();
            if r <= HUBER {
                0.5 * r * r
            } else {
                HUBER * (r - 0.5 * HUBER)
            }
        })
        .sum::<f64>()
        / pairs.len().max(1) as f64
}

fn fit(pairs: &[Pair], initial: Option<Estimate>) -> Result<Estimate, AutoAlignError> {
    let mut e = if let Some(initial) = initial {
        initial
    } else {
        let source: Vec<_> = pairs.iter().map(|p| p.camera).collect();
        let destination: Vec<_> = pairs.iter().map(|p| Point3::from(p.vr.position)).collect();
        Estimate {
            transform: estimate_rigid_transform(&source, &destination)
                .map_err(|_| AutoAlignError::NumericalFailure)?
                .transform,
            offsets: [Vec3::zeros(); 3],
            converged: false,
        }
    };
    e.converged = false;
    let mut lambda = 1e-5;
    for _ in 0..25 {
        let mut h = Normal::zeros();
        let mut g = Delta::zeros();
        for p in pairs {
            let r = residual(p, &e);
            let j = jacobian(p, &e);
            let w = weight(r.norm());
            h += j.transpose() * j * w;
            g += j.transpose() * r * w;
        }
        h /= pairs.len().max(1) as f64;
        g /= pairs.len().max(1) as f64;
        let old = loss(pairs, &e);
        let mut accepted = false;
        for _ in 0..8 {
            let damped = h + Normal::identity() * lambda;
            let delta = damped
                .cholesky()
                .ok_or(AutoAlignError::NumericalFailure)?
                .solve(&(-g));
            if !delta.iter().all(|x| x.is_finite()) {
                return Err(AutoAlignError::NumericalFailure);
            }
            if delta.norm() < 1e-7 {
                // A heavily damped tiny step is not evidence of stationarity.
                e.converged = g.norm() < 1e-6;
                return Ok(e);
            }
            let mut next = e.clone();
            next.transform.rotation = Quat::from_scaled_axis(delta.fixed_rows::<3>(0).into_owned())
                * e.transform.rotation;
            next.transform.translation += delta.fixed_rows::<3>(3);
            for d in 0..3 {
                next.offsets[d] += delta.fixed_rows::<3>(6 + 3 * d);
            }
            if loss(pairs, &next) < old {
                e = next;
                lambda = (lambda * 0.3).max(1e-9);
                accepted = true;
                break;
            }
            lambda *= 10.0;
        }
        if !accepted {
            break;
        }
    }
    let gradient = pairs.iter().fold(Delta::zeros(), |g, p| {
        let r = residual(p, &e);
        g + jacobian(p, &e).transpose() * r * weight(r.norm())
    }) / pairs.len().max(1) as f64;
    e.converged = gradient.norm() < 1e-6;
    Ok(e)
}

fn statistics(pairs: &[Pair], e: &Estimate) -> AutoAlignResiduals {
    let mut s = AutoAlignResiduals {
        samples: [0; 3],
        inliers: [0; 3],
        rms_m: 0.0,
        max_error_m: 0.0,
        all_rms_m: 0.0,
        all_max_error_m: 0.0,
        device_rms_m: [0.0; 3],
    };
    for p in pairs {
        let r = residual(p, e).norm();
        s.samples[p.device] += 1;
        s.all_rms_m += r * r;
        s.all_max_error_m = s.all_max_error_m.max(r);
        if r <= OUTLIER {
            s.inliers[p.device] += 1;
            s.rms_m += r * r;
            s.device_rms_m[p.device] += r * r;
            s.max_error_m = s.max_error_m.max(r);
        }
    }
    s.all_rms_m = (s.all_rms_m / pairs.len().max(1) as f64).sqrt();
    s.rms_m = (s.rms_m / s.inliers.iter().sum::<usize>().max(1) as f64).sqrt();
    for d in 0..3 {
        s.device_rms_m[d] = (s.device_rms_m[d] / s.inliers[d].max(1) as f64).sqrt();
    }
    s
}

fn bad_residual(s: &AutoAlignResiduals, c: AutoAlignConfig) -> bool {
    s.rms_m > c.max_validation_rms_m
        || s.max_error_m > c.max_validation_error_m
        || s.device_rms_m.iter().any(|r| *r > c.max_validation_rms_m)
}

fn scale(pairs: &[Pair], e: &Estimate) -> f64 {
    let n = pairs.len().max(1) as f64;
    let a = pairs.iter().fold(Vec3::zeros(), |a, p| {
        a + e.transform.rotation * p.camera.coords
    }) / n;
    let b = pairs.iter().fold(Vec3::zeros(), |a, p| {
        a + p.vr.position + p.vr.rotation * e.offsets[p.device]
    }) / n;
    let mut numerator = 0.0;
    let mut denominator = 0.0;
    for p in pairs {
        let x = e.transform.rotation * p.camera.coords - a;
        let y = p.vr.position + p.vr.rotation * e.offsets[p.device] - b;
        numerator += x.dot(&y);
        denominator += x.norm_squared();
    }
    numerator / denominator.max(1e-12)
}
