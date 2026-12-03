//! Experimental board-less calibration in the received metric VR world.
//!
//! Call off the tracking thread. Recreate after recenter, person, model, camera
//! epoch, crop or focus changes. No coordinates are logged or persisted here.
//! `passed`, not successful return, is the acceptance decision. See ADR 0010.

use crate::profile::VrSource;
use mocap_core::{
    CameraKey, CameraModel, HostTime, ImageSize, Intrinsics, Joint, Mat3, Point3, Pose3, Vec3,
    VrDevice, VrPoseSample,
};
use nalgebra::Vector2;
use serde::{Deserialize, Serialize};

mod fit;
pub(crate) mod validation;

const LAG: f64 = 0.2;
const GAP: f64 = 0.08;
const GUARD: f64 = 0.282;
const MAX_FRAMES: usize = 3000;
const MAX_VR: usize = 18000;

/// Untuned design limits, not real-world confidence intervals.
#[derive(Debug, Clone, Copy)]
pub struct VrAnchoredConfig {
    pub min_duration_s: f64,
    pub min_samples_per_device: usize,
    pub min_grid_cells: usize,
    pub min_hull_fraction: f64,
    pub min_principal_std_m: f64,
    pub min_depth_ratio: f64,
    pub min_rotation_diversity: f64,
    pub min_condition_ratio: f64,
    pub max_focal_relative_std: f64,
    pub max_principal_std_fraction: f64,
    pub max_median_px: f64,
    pub max_p95_px: f64,
    pub max_cross_rms_m: f64,
    pub max_cross_p95_m: f64,
}

impl Default for VrAnchoredConfig {
    fn default() -> Self {
        Self {
            min_duration_s: 20.0,
            min_samples_per_device: 40,
            min_grid_cells: 8,
            min_hull_fraction: 0.18,
            min_principal_std_m: 0.10,
            min_depth_ratio: 1.3,
            min_rotation_diversity: 0.12,
            min_condition_ratio: 0.002,
            max_focal_relative_std: 0.03,
            max_principal_std_fraction: 0.03,
            max_median_px: 6.0,
            max_p95_px: 18.0,
            max_cross_rms_m: 0.08,
            max_cross_p95_m: 0.12,
        }
    }
}

/// A supplied intrinsic is held exactly fixed, including its distortion model.
pub type KnownIntrinsics = Intrinsics;

/// Coordinate-free collection advice. Ready only invites a solve attempt.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum VrAnchoredHint {
    NeedVr,
    KeepEarsVisible,
    MoveHandsToImageEdges,
    StepCloser,
    StepFarther,
    RotateWrists,
    RaiseAndLowerHands,
    TurnHead,
    CollectMore,
    Ready,
}

/// Collection diagnostics; depth is unavailable until a camera has been solved.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VrAnchoredProgress {
    pub camera: CameraKey,
    pub samples: [usize; 3],
    pub duration_s: f64,
    pub occupied_cells: usize,
    pub hull_fraction: f64,
    pub principal_std_m: f64,
    pub depth_ratio: Option<f64>,
    pub rotation_diversity: [f64; 3],
    pub hint: VrAnchoredHint,
}

/// Every failure prevents acceptance; camera=None denotes a joint gate.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum VrAnchoredGate {
    NeedVr,
    Samples,
    Duration,
    ImageCoverage,
    PlanarMotion,
    DepthSpread,
    HeadRotation,
    LeftWristRotation,
    RightWristRotation,
    Initialization,
    OptimizerNotConverged,
    Conditioning,
    FocalUncertainty,
    PrincipalUncertainty,
    TimeUnobservable,
    TimeAtBoundary,
    OffsetMagnitude,
    TrainingResidual,
    HoldoutResidual,
    TooManyOutliers,
    CrossCameraSamples,
    CrossCamera3d,
    LeaveOneCameraOut,
    InvalidGeometry,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct FailedGate {
    pub camera: Option<CameraKey>,
    pub gate: VrAnchoredGate,
}

/// All residuals are retained in statistics, including holdout outliers.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PixelResiduals {
    pub samples: [usize; 3],
    pub median_px: f64,
    pub p95_px: f64,
    pub rms_px: f64,
    pub device_median_px: [f64; 3],
    pub device_p95_px: [f64; 3],
    /// Counts exceeding 24 pixels at 720p; diagnostic only on holdout.
    pub outliers: [usize; 3],
}

/// No independent cross-camera check exists for a single camera.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CalibrationConfidence {
    SingleCameraUnverified,
    TwoCameraConsistencyOnly,
    IndependentMultiCamera,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CameraCalibration {
    pub camera: CameraKey,
    pub model: CameraModel,
    pub world_from_camera: Pose3,
    pub lag_s: f64,
    pub training: PixelResiduals,
    pub holdout: PixelResiduals,
    /// Data-only marginal std, including nuisance parameters. Zero for fixed
    /// supplied intrinsics does not measure uncertainty in that supplied profile.
    pub focal_std_px: f64,
    pub principal_std_px: [f64; 2],
    pub lag_std_s: f64,
    pub training_progress: VrAnchoredProgress,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MetricResiduals {
    pub samples: usize,
    pub device_samples: [usize; 3],
    pub failed_intersections: usize,
    pub rms_m: f64,
    pub p95_m: f64,
}

/// Sensitive result. Do not write its Debug representation to normal logs.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct VrAnchoredReport {
    #[serde(default)]
    pub vr_source: VrSource,
    pub cameras: Vec<CameraCalibration>,
    /// Device-local RH metres, ordered head, left wrist, right wrist.
    pub offsets_m: [Vec3; 3],
    pub cross_camera: Option<MetricResiduals>,
    /// Per-camera excluded-view reprojection at 720p; requires two OTHER views.
    pub leave_one_out: Vec<(CameraKey, PixelResiduals)>,
    pub conditioning_ratio: f64,
    /// Available check type; it establishes no acceptance unless `passed` is true.
    pub confidence: CalibrationConfidence,
    pub method: String,
    pub world_kind: String,
    pub failed_gates: Vec<FailedGate>,
    pub passed: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum VrAnchoredError {
    #[error("invalid VR-anchored calibration configuration")]
    InvalidConfig,
    #[error("invalid VR-anchored calibration sample")]
    InvalidSample,
    #[error("unknown or duplicate camera")]
    Camera,
    #[error("timestamps must increase in each stream")]
    NonMonotonicTime,
    #[error("calibration collection capacity exceeded")]
    Capacity,
}

#[derive(Clone, Copy)]
struct Frame {
    time: f64,
    pixels: [Option<Vector2<f64>>; 3],
}
struct Camera {
    id: CameraKey,
    size: ImageSize,
    known: Option<Intrinsics>,
    frames: Vec<Frame>,
    progress: std::sync::Mutex<validation::CollectionProgress>,
}
#[derive(Clone, Copy)]
struct Observation {
    camera: usize,
    device: usize,
    time: f64,
    pixel: Vector2<f64>,
}

/// Bounded in-memory collector. Camera identifiers are stored in sorted order.
pub struct VrAnchoredCalibration {
    config: VrAnchoredConfig,
    vr_source: VrSource,
    cameras: Vec<Camera>,
    vr: [Vec<VrPoseSample>; 3],
    vr_gap_counts: [Vec<usize>; 3],
    fixed_offsets: Option<[Vec3; 3]>,
}

impl VrAnchoredCalibration {
    /// Validate finite, positive thresholds and bounded collection limits.
    pub fn new(config: VrAnchoredConfig) -> Result<Self, VrAnchoredError> {
        Self::new_with_source(config, VrSource::default())
    }

    /// Create a solver with offset limits for the selected VR pose source.
    pub fn new_with_source(
        config: VrAnchoredConfig,
        vr_source: VrSource,
    ) -> Result<Self, VrAnchoredError> {
        let c = config;
        let positive = [
            c.min_duration_s,
            c.min_hull_fraction,
            c.min_principal_std_m,
            c.min_depth_ratio,
            c.min_rotation_diversity,
            c.min_condition_ratio,
            c.max_focal_relative_std,
            c.max_principal_std_fraction,
            c.max_median_px,
            c.max_p95_px,
            c.max_cross_rms_m,
            c.max_cross_p95_m,
        ];
        if positive.iter().any(|x| !x.is_finite() || *x <= 0.0)
            || c.min_duration_s > 100.0
            || !(12..=120).contains(&c.min_samples_per_device)
            || !(1..=16).contains(&c.min_grid_cells)
            || c.min_hull_fraction > 1.0
            || c.min_depth_ratio <= 1.0
            || c.min_condition_ratio > 1.0
            || c.max_median_px > c.max_p95_px
        {
            return Err(VrAnchoredError::InvalidConfig);
        }
        Ok(Self {
            config,
            vr_source,
            cameras: Vec::new(),
            vr: std::array::from_fn(|_| Vec::new()),
            vr_gap_counts: std::array::from_fn(|_| Vec::new()),
            fixed_offsets: None,
        })
    }

    /// Reuse device offsets when registering cameras into an existing VR world.
    /// Call before collecting; the temporal holdout still validates every camera.
    pub fn set_fixed_offsets(&mut self, offsets: [Vec3; 3]) -> Result<(), VrAnchoredError> {
        if self.cameras.iter().any(|c| !c.frames.is_empty())
            || self.vr.iter().any(|v| !v.is_empty())
            || offsets.iter().enumerate().any(|(d, v)| {
                v.iter().any(|x| !x.is_finite()) || v.norm() > self.vr_source.offset_limit_m(d)
            })
        {
            return Err(VrAnchoredError::InvalidSample);
        }
        self.fixed_offsets = Some(offsets);
        Ok(())
    }

    /// Register up to four cameras before collecting keypoints.
    pub fn add_camera(
        &mut self,
        camera: CameraKey,
        width: u32,
        height: u32,
        known: Option<KnownIntrinsics>,
    ) -> Result<(), VrAnchoredError> {
        if self.cameras.iter().any(|c| c.id == camera) {
            return Err(VrAnchoredError::Camera);
        }
        if self.cameras.len() >= 4 {
            return Err(VrAnchoredError::Capacity);
        }
        let size = ImageSize { width, height };
        if width == 0
            || height == 0
            || width > 16384
            || height > 16384
            || known
                .is_some_and(|i| i.size != size || crate::geometry::check_intrinsics(&i).is_err())
        {
            return Err(VrAnchoredError::InvalidSample);
        }
        self.cameras.push(Camera {
            id: camera,
            size,
            known,
            frames: Vec::new(),
            progress: Default::default(),
        });
        self.cameras.sort_by_key(|c| c.id);
        Ok(())
    }

    /// Source pixels, score >=0.5; both ears are required for the head midpoint.
    pub fn push_keypoints(
        &mut self,
        camera: CameraKey,
        time: HostTime,
        points: &[(Joint, f64, f64, f32)],
    ) -> Result<(), VrAnchoredError> {
        let c = self
            .cameras
            .iter_mut()
            .find(|c| c.id == camera)
            .ok_or(VrAnchoredError::Camera)?;
        check_time(
            time,
            c.frames.first().map(|f| f.time),
            c.frames.last().map(|f| f.time),
            c.frames.len(),
            MAX_FRAMES,
        )?;
        let mut seen = [false; mocap_core::JOINT_COUNT];
        let mut joints = [None; mocap_core::JOINT_COUNT];
        for &(j, u, v, s) in points {
            if seen[j.index()]
                || ![u, v, f64::from(s)].iter().all(|x| x.is_finite())
                || !(0.0..=1.0).contains(&s)
                || u < 0.0
                || v < 0.0
                || u >= f64::from(c.size.width)
                || v >= f64::from(c.size.height)
            {
                return Err(VrAnchoredError::InvalidSample);
            }
            seen[j.index()] = true;
            if s >= 0.5 {
                joints[j.index()] = Some(Vector2::new(u, v));
            }
        }
        let head = joints[Joint::LeftEar.index()]
            .zip(joints[Joint::RightEar.index()])
            .map(|(a, b)| (a + b) * 0.5);
        c.frames.push(Frame {
            time: time.as_secs_f64(),
            pixels: [
                head,
                joints[Joint::LeftWrist.index()],
                joints[Joint::RightWrist.index()],
            ],
        });
        Ok(())
    }

    /// Accept metric RH VR poses with monotonic host receive timestamps.
    pub fn push_vr(&mut self, sample: &VrPoseSample) -> Result<(), VrAnchoredError> {
        let d = device_index(sample.device);
        let v = &mut self.vr[d];
        check_time(
            sample.received_at,
            v.first().map(|p| p.received_at.as_secs_f64()),
            v.last().map(|p| p.received_at.as_secs_f64()),
            v.len(),
            MAX_VR,
        )?;
        if sample
            .pose
            .position
            .iter()
            .any(|x| !x.is_finite() || x.abs() > 100.0)
            || sample.pose.rotation.coords.iter().any(|x| !x.is_finite())
            || (sample.pose.rotation.norm() - 1.0).abs() > 1e-6
        {
            return Err(VrAnchoredError::InvalidSample);
        }
        let gaps = &mut self.vr_gap_counts[d];
        let gap = v
            .last()
            .is_some_and(|p| sample.received_at.as_secs_f64() - p.received_at.as_secs_f64() > GAP);
        gaps.push(gaps.last().copied().unwrap_or(0) + usize::from(gap));
        v.push(*sample);
        Ok(())
    }

    /// Aggregate diagnostics without positions or orientations.
    ///
    /// Statistics consume newly VR-bracketed frames once, including frames that
    /// arrived before their VR samples. Counts, duration, grid and motion use all
    /// valid observations. Hull area is a conservative approximation using the
    /// extreme pixels in 64 fixed image-plane directions. Cached storage and
    /// repeated calls without new data are bounded independently of collection
    /// length. This advice cache is never used by `solve()` or its gates.
    pub fn progress(&self) -> Vec<VrAnchoredProgress> {
        self.cameras
            .iter()
            .enumerate()
            .map(|(i, _)| validation::collection_progress(self, i))
            .collect()
    }

    /// Fit training data only, then evaluate the untouched later time block.
    pub fn solve(&self) -> Result<VrAnchoredReport, VrAnchoredError> {
        Ok(fit::solve(self))
    }

    fn observations(&self) -> Vec<Observation> {
        let mut out = Vec::new();
        for (camera, c) in self.cameras.iter().enumerate() {
            for f in &c.frames {
                for d in 0..3 {
                    if let Some(pixel) = f.pixels[d]
                        && self.interval_valid(d, f.time - LAG - 0.001, f.time + LAG + 0.001)
                    {
                        out.push(Observation {
                            camera,
                            device: d,
                            time: f.time,
                            pixel,
                        });
                    }
                }
            }
        }
        out
    }

    // Split on collection metadata, never on detected or VR-matched samples.
    // In particular, losing detections at the end must not move training back.
    fn split_time(&self) -> Option<f64> {
        let first = self
            .cameras
            .iter()
            .filter_map(|c| c.frames.first())
            .map(|f| f.time)
            .reduce(f64::min)?;
        let last = self
            .cameras
            .iter()
            .filter_map(|c| c.frames.last())
            .map(|f| f.time)
            .reduce(f64::max)?;
        Some(first + 0.7 * (last - first))
    }

    fn interval_valid(&self, d: usize, start: f64, end: f64) -> bool {
        let v = &self.vr[d];
        if self.interpolate(d, start).is_none() || self.interpolate(d, end).is_none() {
            return false;
        }
        let lo = v
            .partition_point(|p| p.received_at.as_secs_f64() < start)
            .saturating_sub(1);
        let hi = v
            .partition_point(|p| p.received_at.as_secs_f64() <= end)
            .min(v.len() - 1);
        v[lo..=hi]
            .windows(2)
            .all(|w| w[1].received_at.as_secs_f64() - w[0].received_at.as_secs_f64() <= GAP)
    }

    fn interpolate(&self, d: usize, time: f64) -> Option<Pose3> {
        let v = &self.vr[d];
        let hi = v.partition_point(|p| p.received_at.as_secs_f64() < time);
        if let Some(p) = v.get(hi)
            && (p.received_at.as_secs_f64() - time).abs() < 1e-10
        {
            return Some(p.pose);
        }
        if hi == 0 || hi == v.len() {
            return None;
        }
        let (a, b) = (v[hi - 1], v[hi]);
        let dt = b.received_at.as_secs_f64() - a.received_at.as_secs_f64();
        if dt > GAP {
            return None;
        }
        let t = (time - a.received_at.as_secs_f64()) / dt;
        Some(Pose3 {
            position: a.pose.position.lerp(&b.pose.position, t),
            rotation: a.pose.rotation.slerp(&b.pose.rotation, t),
        })
    }
}

fn check_time(
    t: HostTime,
    first: Option<f64>,
    last: Option<f64>,
    n: usize,
    cap: usize,
) -> Result<(), VrAnchoredError> {
    if t.0 < 0 {
        return Err(VrAnchoredError::InvalidSample);
    }
    let t = t.as_secs_f64();
    if last.is_some_and(|v| t <= v) {
        return Err(VrAnchoredError::NonMonotonicTime);
    }
    if n >= cap || first.is_some_and(|v| t - v > 120.0) {
        return Err(VrAnchoredError::Capacity);
    }
    Ok(())
}
fn device_index(d: VrDevice) -> usize {
    match d {
        VrDevice::Head => 0,
        VrDevice::LeftWrist => 1,
        VrDevice::RightWrist => 2,
    }
}
fn fail(report: &mut VrAnchoredReport, camera: Option<CameraKey>, gate: VrAnchoredGate) {
    let f = FailedGate { camera, gate };
    if !report.failed_gates.contains(&f) {
        report.failed_gates.push(f);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mocap_core::DeviceId;

    #[test]
    fn steamvr_accepts_longer_wrist_offsets_and_keeps_the_head_bound() {
        let mut osc = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
        let mut steam =
            VrAnchoredCalibration::new_with_source(VrAnchoredConfig::default(), VrSource::Steamvr)
                .unwrap();
        let wrist = [
            Vec3::zeros(),
            Vec3::new(0.25, 0.0, 0.0),
            Vec3::new(0.2, 0.0, 0.0),
        ];
        assert!(osc.set_fixed_offsets(wrist).is_err());
        steam.set_fixed_offsets(wrist).unwrap();
        assert_eq!(fit::solve(&steam).vr_source, VrSource::Steamvr);
        let mut oversized = wrist;
        oversized[1].x = 0.251;
        assert!(steam.set_fixed_offsets(oversized).is_err());
        oversized = wrist;
        oversized[0].x = 0.201;
        assert!(steam.set_fixed_offsets(oversized).is_err());
    }

    #[test]
    fn fixed_offsets_must_be_physical_and_set_before_collection() {
        let mut s = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
        assert!(
            s.set_fixed_offsets([Vec3::new(f64::NAN, 0.0, 0.0); 3])
                .is_err()
        );
        assert!(s.set_fixed_offsets([Vec3::new(0.3, 0.0, 0.0); 3]).is_err());
        let offsets = [Vec3::new(0.01, -0.02, 0.03); 3];
        s.set_fixed_offsets(offsets).unwrap();
        assert_eq!(s.fixed_offsets, Some(offsets));
        s.push_vr(&VrPoseSample {
            device: VrDevice::Head,
            pose: Pose3::identity(),
            received_at: HostTime(0),
        })
        .unwrap();
        assert!(s.set_fixed_offsets(offsets).is_err());
    }

    #[test]
    fn cached_collection_statistics_follow_all_valid_observations() {
        let mut s = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
        let keys = [2, 0].map(|index| CameraKey {
            device: DeviceId::LOCAL,
            index,
        });
        for key in keys {
            s.add_camera(key, 1280, 720, None).unwrap();
        }
        for tick in 0..1200 {
            let time = tick as f64 / 180.0;
            // Camera-first delivery leaves an unbracketed suffix in each cache.
            if tick % 3 == 0 {
                for key in keys {
                    let u = 600.0 + 500.0 * (time * 1.1).sin();
                    let v = 340.0 + 300.0 * (time * 1.7).cos();
                    let mut points = vec![
                        (Joint::LeftEar, u - 5.0, v, 0.9),
                        (Joint::RightEar, u + 5.0, v, 0.9),
                        (Joint::LeftWrist, 1200.0 - u, v, 0.9),
                        (Joint::RightWrist, u, 700.0 - v, 0.9),
                    ];
                    if tick % 11 == 0 {
                        points.remove(1);
                    }
                    s.push_keypoints(key, HostTime::from_secs_f64(time), &points)
                        .unwrap();
                }
            }
            if tick % 2 == 0 {
                for device in [VrDevice::Head, VrDevice::LeftWrist, VrDevice::RightWrist] {
                    // Missing prefix, per-device outage, and later resumption.
                    if device == VrDevice::LeftWrist && (tick < 50 || (360..420).contains(&tick)) {
                        continue;
                    }
                    s.push_vr(&VrPoseSample {
                        device,
                        received_at: HostTime::from_secs_f64(time),
                        pose: Pose3 {
                            position: Vec3::new(time.sin(), (time * 1.7).cos(), (time * 1.3).sin()),
                            rotation: mocap_core::Quat::from_euler_angles(
                                time.sin(),
                                time.cos(),
                                time * 0.3,
                            ),
                        },
                    })
                    .unwrap();
                }
            }
            if tick % 37 == 0 || tick == 1199 {
                let actual = s.progress();
                assert_eq!(actual, s.progress(), "unchanged data must be idempotent");
                let observations = s.observations();
                for (c, p) in actual.iter().enumerate() {
                    let full = validation::progress(&s, c, &observations, None, 0.0);
                    assert_eq!(p.samples, full.samples);
                    assert_eq!(p.duration_s, full.duration_s);
                    assert_eq!(p.occupied_cells, full.occupied_cells);
                    assert_eq!(p.depth_ratio, None);
                    assert!((p.principal_std_m - full.principal_std_m).abs() < 1e-8);
                    for (a, b) in p.rotation_diversity.iter().zip(full.rotation_diversity) {
                        assert!((a - b).abs() < 1e-8);
                    }
                    assert!(p.hull_fraction <= full.hull_fraction + 1e-12);
                    assert!(full.hull_fraction - p.hull_fraction < 0.005);
                    assert_eq!(p.hint, full.hint);
                }
            }
        }
    }

    #[test]
    fn split_does_not_follow_holdout_detection_or_vr_availability() {
        let mut s = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
        let key = CameraKey {
            device: DeviceId::LOCAL,
            index: 0,
        };
        s.add_camera(key, 1280, 720, None).unwrap();
        for time in 0..=30 {
            s.push_keypoints(
                key,
                HostTime::from_secs_f64(time as f64),
                &[(Joint::LeftWrist, 500.0, 300.0, 0.9)],
            )
            .unwrap();
        }
        let split = s.split_time();
        assert_eq!(split, Some(21.0));
        for frame in s.cameras[0].frames.iter_mut().filter(|f| f.time > 25.0) {
            frame.pixels = [None; 3];
        }
        assert_eq!(s.split_time(), split);
        assert!(s.observations().is_empty());
        assert_eq!(s.split_time(), split);
    }

    #[test]
    fn two_cameras_are_only_a_consistency_check() {
        let mut s = VrAnchoredCalibration::new(VrAnchoredConfig::default()).unwrap();
        for index in 0..2 {
            s.add_camera(
                CameraKey {
                    device: DeviceId::LOCAL,
                    index,
                },
                1280,
                720,
                None,
            )
            .unwrap();
        }
        let report = s.solve().unwrap();
        assert_eq!(
            report.confidence,
            CalibrationConfidence::TwoCameraConsistencyOnly
        );
        assert!(!report.passed);
        assert!(report.leave_one_out.is_empty());
    }
}
