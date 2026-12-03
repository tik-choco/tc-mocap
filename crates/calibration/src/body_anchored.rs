//! Experimental calibration from one moving person, without a board or VR.
//!
//! Observations remain in memory. Call `solve` off the tracking thread; only
//! `report.passed` permits adoption. Height and upright/contact assumptions are
//! external metric evidence, not independently measured gravity or stature.

use crate::geometry::percentile;
use crate::vr_anchored::validation::undistort;
pub use crate::vr_anchored::{CalibrationConfidence, KnownIntrinsics};
use mocap_core::{
    CameraKey, CameraModel, HostTime, ImageSize, Intrinsics, Joint, Mat3, Point3, Pose3, Vec3,
};
use nalgebra::Vector2;
use serde::{Deserialize, Serialize};

mod bundle;
mod initialize;
mod monocular;
mod observations;
mod registration;
pub use registration::*;
mod validation;
mod world;

const MAX_FRAMES: usize = 3000;
const GAP: f64 = 0.08;
const LAG: f64 = 0.1;
const GUARD: f64 = 0.282;
const JOINTS: usize = mocap_core::JOINT_COUNT;
// Symmetric limb groups, then shoulder and pelvis widths.
const BONES: &[(usize, usize, usize)] = &[
    (5, 7, 0),
    (6, 8, 0),
    (7, 9, 1),
    (8, 10, 1),
    (11, 13, 2),
    (12, 14, 2),
    (13, 15, 3),
    (14, 16, 3),
    (5, 11, 4),
    (6, 12, 4),
    (5, 6, 5),
    (11, 12, 6),
];

/// Untuned design thresholds; no field is a measured confidence interval.
#[derive(Debug, Clone, Copy)]
pub struct BodyAnchoredConfig {
    pub min_shared_frames: usize,
    pub min_coverage_fraction: f64,
    pub min_motion_fraction: f64,
    pub max_median_px: f64,
    pub max_p95_px: f64,
    pub max_focal_relative_std: f64,
    pub max_iterations: usize,
}
impl Default for BodyAnchoredConfig {
    fn default() -> Self {
        Self {
            min_shared_frames: 24,
            min_coverage_fraction: 0.12,
            min_motion_fraction: 0.06,
            max_median_px: 6.0,
            max_p95_px: 18.0,
            max_focal_relative_std: 0.15,
            max_iterations: 65,
        }
    }
}

/// A failure prevents adoption even when numerical camera estimates exist.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BodyAnchoredGate {
    TooFewCameras,
    TooFewSharedFrames,
    InsufficientMotion,
    InsufficientCoverage,
    DegenerateGeometry,
    UnstableFocal,
    HeightMissing,
    HeightOutOfRange,
    MirroredImageSuspected,
    ResidualTooHigh,
    FloorUnobservable,
    TimeUnobservable,
    OptimizerNotConverged,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum BodyAnchoredHint {
    AddCamera,
    CollectMore,
    SwingArms,
    WalkInFullView,
    Ready,
}
impl BodyAnchoredHint {
    pub fn message_ja(self) -> &'static str {
        match self {
            Self::AddCamera => "カメラを2台以上追加して",
            Self::CollectMore => "全身を映して観測を続けて",
            Self::SwingArms => "腕を大きく回して",
            Self::WalkInFullView => "全身が映る位置で歩いて",
            Self::Ready => "校正を試せます",
        }
    }
}

/// Coordinate-free diagnostics. Ready is advice, not calibration acceptance.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyAnchoredProgress {
    pub camera: CameraKey,
    pub frames: usize,
    pub usable_frames: usize,
    pub duration_s: f64,
    pub coverage_percent: f64,
    pub motion_fraction: f64,
    pub pair_overlap: Vec<(CameraKey, usize)>,
    pub hint: BodyAnchoredHint,
}

/// Finite residuals in 720p-equivalent pixels. Single-view calibration uses
/// causal temporal predictions; multiple views use geometric reprojection.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyPixelResiduals {
    pub samples: usize,
    /// Frames with at least six successfully reprojected joints.
    pub frames: usize,
    pub failed: usize,
    /// Observations without sufficient source views, training points or temporal history.
    pub unavailable: usize,
    pub median_px: f64,
    pub p95_px: f64,
    pub rms_px: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyCameraCalibration {
    pub camera: CameraKey,
    pub model: CameraModel,
    pub world_from_camera: Pose3,
    /// Sample this stream at reference time + lag. Camera zero has lag zero.
    pub lag_s: f64,
    pub training: BodyPixelResiduals,
    pub holdout: BodyPixelResiduals,
    /// Local linearized error with the symmetric constant-bone assumption.
    /// None means unobservable; zero means supplied, exactly fixed intrinsics.
    pub focal_relative_std: Option<f64>,
}

/// Repeatability diagnostics, not calibrated uncertainty or gravity evidence.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyWorldConfidence {
    pub standing_frames: usize,
    pub ear_frames: usize,
    pub contact_frames: usize,
    pub scale_relative_mad: f64,
    pub floor_mad_m: f64,
    pub up_spread_deg: f64,
    pub facing_concentration: f64,
    pub anthropometric_ratio: f64,
}

/// Candidate training evidence before robust world consistency checks.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyWorldEvidence {
    pub upright_frames: usize,
    pub ear_frames: usize,
    pub contact_frames: usize,
}

/// Pair-subset disagreement is consistency, not error against independent truth.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyCrossCameraResiduals {
    pub samples: usize,
    pub failed: usize,
    pub rms_m: f64,
    pub p95_m: f64,
}

/// Numerical diagnostics without observations or coordinates.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyOptimizationDiagnostics {
    pub iterations: usize,
    pub accepted_steps: usize,
    pub initial_cost: f64,
    pub final_cost: f64,
    pub converged: bool,
}

/// Sensitive camera poses; do not log or persist the Debug representation.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct BodyAnchoredReport {
    /// Single-view anatomy/floor assumptions, never independent depth evidence.
    #[serde(default)]
    pub monocular: bool,
    /// Unknown focal length was unobservable; a 60 degree horizontal FOV was used.
    #[serde(default)]
    pub assumed_fov: bool,
    /// Relative temporal bone-length dispersion under the monocular plane lift.
    #[serde(default)]
    pub bone_length_relative_mad: Option<f64>,
    pub cameras: Vec<BodyCameraCalibration>,
    pub leave_one_out: Vec<(CameraKey, BodyPixelResiduals)>,
    pub cross_camera: Option<BodyCrossCameraResiduals>,
    pub world: Option<BodyWorldConfidence>,
    pub world_evidence: Option<BodyWorldEvidence>,
    pub optimization: Option<BodyOptimizationDiagnostics>,
    pub confidence: CalibrationConfidence,
    pub method: String,
    pub world_kind: String,
    pub failed_gates: Vec<BodyAnchoredGate>,
    pub passed: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum BodyAnchoredError {
    #[error("invalid body calibration configuration")]
    InvalidConfig,
    #[error("invalid body calibration sample")]
    InvalidSample,
    #[error("unknown or duplicate camera")]
    Camera,
    #[error("timestamps must increase in each stream")]
    NonMonotonicTime,
    #[error("body calibration collection capacity exceeded")]
    Capacity,
}

#[derive(Clone)]
struct Frame {
    time: f64,
    pixels: [Option<Vector2<f64>>; JOINTS],
}
#[derive(Clone)]
struct Camera {
    id: CameraKey,
    size: ImageSize,
    known: Option<Intrinsics>,
    frames: Vec<Frame>,
}
struct Sample {
    time: f64,
    pixels: Vec<[Option<Vector2<f64>>; JOINTS]>,
}
#[derive(Clone)]
struct Estimate {
    models: Vec<CameraModel>,
    lags: Vec<f64>,
    points: Vec<[Option<Point3>; JOINTS]>,
}

/// Up to four static cameras and 3,000 frames per stream, kept only in memory.
pub struct BodyAnchoredCalibration {
    config: BodyAnchoredConfig,
    height_m: Option<f64>,
    cameras: Vec<Camera>,
}
impl BodyAnchoredCalibration {
    /// Invalid or absent height is reported by solve as an explicit gate.
    pub fn new(
        config: BodyAnchoredConfig,
        height_m: Option<f64>,
    ) -> Result<Self, BodyAnchoredError> {
        let c = config;
        if !(12..=100).contains(&c.min_shared_frames)
            || !(1..=100).contains(&c.max_iterations)
            || ![
                c.min_coverage_fraction,
                c.min_motion_fraction,
                c.max_median_px,
                c.max_p95_px,
                c.max_focal_relative_std,
            ]
            .iter()
            .all(|v| v.is_finite() && *v > 0.0)
            || c.min_coverage_fraction > 1.0
            || c.min_motion_fraction > 1.0
            || c.max_focal_relative_std > 1.0
            || c.max_median_px > c.max_p95_px
        {
            return Err(BodyAnchoredError::InvalidConfig);
        }
        Ok(Self {
            config,
            height_m,
            cameras: Vec::new(),
        })
    }

    /// Register cameras before collecting; known intrinsics remain exactly fixed.
    pub fn add_camera(
        &mut self,
        camera: CameraKey,
        width: u32,
        height: u32,
        known: Option<KnownIntrinsics>,
    ) -> Result<(), BodyAnchoredError> {
        if self.cameras.iter().any(|c| c.id == camera)
            || self.cameras.iter().any(|c| !c.frames.is_empty())
        {
            return Err(BodyAnchoredError::Camera);
        }
        if self.cameras.len() >= 4 {
            return Err(BodyAnchoredError::Capacity);
        }
        let size = ImageSize { width, height };
        if width == 0
            || height == 0
            || width > 16384
            || height > 16384
            || known
                .is_some_and(|i| i.size != size || crate::geometry::check_intrinsics(&i).is_err())
        {
            return Err(BodyAnchoredError::InvalidSample);
        }
        self.cameras.push(Camera {
            id: camera,
            size,
            known,
            frames: Vec::new(),
        });
        self.cameras.sort_by_key(|c| c.id);
        Ok(())
    }

    /// Accept non-mirrored distorted source pixels on the common host clock.
    pub fn push_keypoints(
        &mut self,
        camera: CameraKey,
        time: HostTime,
        points: &[(Joint, f64, f64, f32)],
    ) -> Result<(), BodyAnchoredError> {
        let c = self
            .cameras
            .iter_mut()
            .find(|c| c.id == camera)
            .ok_or(BodyAnchoredError::Camera)?;
        if time.0 < 0 {
            return Err(BodyAnchoredError::InvalidSample);
        }
        let time = time.as_secs_f64();
        if c.frames.last().is_some_and(|f| time <= f.time) {
            return Err(BodyAnchoredError::NonMonotonicTime);
        }
        if c.frames.len() >= MAX_FRAMES || c.frames.first().is_some_and(|f| time - f.time > 120.0) {
            return Err(BodyAnchoredError::Capacity);
        }
        let mut pixels = [None; JOINTS];
        let mut seen = [false; JOINTS];
        for &(j, u, v, s) in points {
            if seen[j.index()]
                || ![u, v, s as f64].iter().all(|v| v.is_finite())
                || !(0.0..=1.0).contains(&s)
                || u < 0.0
                || v < 0.0
                || u >= width(c)
                || v >= c.size.height as f64
            {
                return Err(BodyAnchoredError::InvalidSample);
            }
            seen[j.index()] = true;
            if s >= 0.5 && !matches!(j, Joint::LeftEye | Joint::RightEye) {
                pixels[j.index()] = Some(Vector2::new(u, v));
            }
        }
        c.frames.push(Frame { time, pixels });
        Ok(())
    }

    pub fn progress(&self) -> Vec<BodyAnchoredProgress> {
        validation::progress(self)
    }

    /// Fit the first 70% of clock time, validate the last 30%, with a lag guard.
    pub fn solve(&self) -> Result<BodyAnchoredReport, BodyAnchoredError> {
        Ok(if self.cameras.len() == 1 {
            monocular::solve(self)
        } else {
            validation::solve(self)
        })
    }
}
fn width(c: &Camera) -> f64 {
    c.size.width as f64
}

fn interpolate(c: &Camera, time: f64) -> [Option<Vector2<f64>>; JOINTS] {
    let index = c.frames.partition_point(|f| f.time < time);
    if let Some(f) = c.frames.get(index)
        && (f.time - time).abs() < 1e-8
    {
        return f.pixels;
    }
    if index == 0 || index == c.frames.len() {
        return [None; JOINTS];
    }
    let (a, b) = (&c.frames[index - 1], &c.frames[index]);
    if b.time - a.time > GAP {
        return [None; JOINTS];
    }
    let f = (time - a.time) / (b.time - a.time);
    std::array::from_fn(|j| a.pixels[j].zip(b.pixels[j]).map(|(a, b)| a + (b - a) * f))
}

fn triangulate(models: &[CameraModel], pixels: &[Option<Vector2<f64>>]) -> Option<Point3> {
    let rays: Vec<_> = models
        .iter()
        .zip(pixels)
        .filter_map(|(m, p)| p.map(|p| (*m, p)))
        .collect();
    if rays.len() < 2 {
        return None;
    }
    let mut a = Mat3::zeros();
    let mut b = Vec3::zeros();
    for (m, p) in &rays {
        let n = undistort(&m.intrinsics, *p)?;
        let r = m.extrinsics.rotation.inverse() * Vec3::new(n.x, n.y, 1.0).normalize();
        let plane = Mat3::identity() - r * r.transpose();
        a += plane;
        b += plane * m.extrinsics.center().coords;
    }
    let eigen = a.symmetric_eigen().eigenvalues;
    if eigen.min() / eigen.max() < 0.002 {
        return None;
    }
    let p = Point3::from(a.lu().solve(&b)?);
    if !p.coords.iter().all(|v| v.is_finite())
        || rays
            .iter()
            .any(|(m, _)| m.extrinsics.world_to_camera(&p).z <= 0.0)
    {
        return None;
    }
    Some(p)
}
