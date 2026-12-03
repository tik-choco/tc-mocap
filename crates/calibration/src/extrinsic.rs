use crate::{CalibrationError, Result, geometry, pnp};
use mocap_core::{Extrinsics, HostTime, Intrinsics, Point3, Vec3};
use nalgebra::Vector2;
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

/// One frame of known world points; a moving board needs a known world pose.
#[derive(Debug, Clone, PartialEq)]
pub struct BoardObservation {
    id: u64,
    time: HostTime,
    world_points: Vec<Point3>,
    image_points: Vec<Vector2<f64>>,
    normal_world: Vec3,
}

impl BoardObservation {
    /// Construct a planar board view with a known world-space unit normal.
    pub fn new(
        id: u64,
        time: HostTime,
        world_points: Vec<Point3>,
        image_points: Vec<Vector2<f64>>,
        normal_world: Vec3,
    ) -> Result<Self> {
        if world_points.len() < 4
            || world_points.len() != image_points.len()
            || !image_points.iter().all(|p| p.iter().all(|v| v.is_finite()))
            || !normal_world.iter().all(|v| v.is_finite())
            || (normal_world.norm() - 1.0).abs() > 1e-6
        {
            return Err(CalibrationError::InvalidInput("board observation"));
        }
        let (_, basis, spread) = geometry::principal(&world_points)?;
        if spread.z > spread.x * 1e-10 || basis.column(2).dot(&normal_world).abs() < 1.0 - 1e-6 {
            return Err(CalibrationError::InvalidInput("board plane normal"));
        }
        Ok(Self {
            id,
            time,
            world_points,
            image_points,
            normal_world,
        })
    }

    /// Caller-assigned unique observation id, independent of point ids.
    pub fn id(&self) -> u64 {
        self.id
    }
    /// Monotonic frame time; reused frames cannot be validation samples.
    pub fn time(&self) -> HostTime {
        self.time
    }
    /// Known metric corner positions in world space.
    pub fn world_points(&self) -> &[Point3] {
        &self.world_points
    }
    /// Observed distorted source pixels.
    pub fn image_points(&self) -> &[Vector2<f64>] {
        &self.image_points
    }
    /// Known unit board normal in world space.
    pub fn normal_world(&self) -> Vec3 {
        self.normal_world
    }
}

/// A checked partition; validation frames never enter the fitting routines.
#[derive(Debug, Clone)]
pub struct CalibrationDataset {
    fit: Vec<BoardObservation>,
    validation: Vec<BoardObservation>,
}

impl CalibrationDataset {
    /// Refuse empty partitions, repeated ids/times, and relabelled duplicate views.
    pub fn new(fit: Vec<BoardObservation>, validation: Vec<BoardObservation>) -> Result<Self> {
        if fit.is_empty() || validation.is_empty() {
            return Err(CalibrationError::InvalidInput(
                "empty calibration partition",
            ));
        }
        let mut ids = HashSet::new();
        let mut times = HashSet::new();
        for frame in fit.iter().chain(&validation) {
            if !ids.insert(frame.id) || !times.insert(frame.time) {
                return Err(CalibrationError::ValidationOverlap);
            }
        }
        for a in &fit {
            for b in &validation {
                if a.world_points == b.world_points && a.image_points == b.image_points {
                    return Err(CalibrationError::ValidationOverlap);
                }
            }
        }
        Ok(Self { fit, validation })
    }
    /// Observations used only for fitting.
    pub fn fit(&self) -> &[BoardObservation] {
        &self.fit
    }
    /// Held-out observations used only for validation.
    pub fn validation(&self) -> &[BoardObservation] {
        &self.validation
    }
}

/// Hard frame rejection limits at 720p; camera-center limits are metric.
#[derive(Debug, Clone, Copy)]
pub struct ExtrinsicConfig {
    pub max_frame_median_px_720: f64,
    pub max_center_deviation_m: f64,
    pub max_rotation_deviation_rad: f64,
    pub min_inlier_frames: usize,
}

impl Default for ExtrinsicConfig {
    fn default() -> Self {
        Self {
            max_frame_median_px_720: 5.0,
            max_center_deviation_m: 0.05,
            max_rotation_deviation_rad: 5.0_f64.to_radians(),
            min_inlier_frames: 3,
        }
    }
}

/// Conservative spread across frame estimates and deterministic temporal subsets.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ExtrinsicStability {
    pub center_spread_p95_m: f64,
    pub rotation_spread_p95_rad: f64,
    pub subset_center_max_m: f64,
    pub subset_rotation_max_rad: f64,
    pub subset_count: usize,
}

/// Fitted pose bound to its original fit data and exact intrinsics.
#[derive(Debug, Clone)]
pub struct ExtrinsicCalibration {
    extrinsics: Extrinsics,
    pub(crate) stability: ExtrinsicStability,
    pub(crate) accepted_frame_ids: Vec<u64>,
    rejected_frame_ids: Vec<u64>,
    fit_residuals_px: Vec<f64>,
    pub(crate) intrinsics: Intrinsics,
    pub(crate) fit_data: Vec<BoardObservation>,
}

impl ExtrinsicCalibration {
    /// World-to-camera rigid transform, with no scale fitting.
    pub fn extrinsics(&self) -> Extrinsics {
        self.extrinsics
    }

    /// Spread across independent temporal subsets and individual fit frames.
    pub fn stability(&self) -> &ExtrinsicStability {
        &self.stability
    }
    /// Fit-frame ids accepted by the robust fitting stage.
    pub fn accepted_frame_ids(&self) -> &[u64] {
        &self.accepted_frame_ids
    }
    /// Fit-frame ids rejected for solver failure or inconsistent geometry.
    pub fn rejected_frame_ids(&self) -> &[u64] {
        &self.rejected_frame_ids
    }
    /// Training residuals for diagnostics; never used as held-out quality evidence.
    pub fn fit_residuals_px(&self) -> &[f64] {
        &self.fit_residuals_px
    }
}

/// Fit a fixed camera over time, reject inconsistent frames, and measure stability.
pub fn calibrate_extrinsics(
    dataset: &CalibrationDataset,
    intrinsics: &Intrinsics,
    config: ExtrinsicConfig,
) -> Result<ExtrinsicCalibration> {
    geometry::check_intrinsics(intrinsics)?;
    if ![
        config.max_frame_median_px_720,
        config.max_center_deviation_m,
        config.max_rotation_deviation_rad,
    ]
    .iter()
    .all(|v| v.is_finite() && *v > 0.0)
        || config.min_inlier_frames < 3
    {
        return Err(CalibrationError::InvalidInput("extrinsic rejection limits"));
    }
    let estimates: Vec<_> = dataset
        .fit
        .iter()
        .map(|frame| {
            pnp::solve_pnp_with_residuals(&frame.world_points, &frame.image_points, intrinsics)
        })
        .collect();
    let poses: Vec<_> = estimates
        .iter()
        .filter_map(|e| e.as_ref().ok().map(|s| s.extrinsics))
        .collect();
    if poses.len() < config.min_inlier_frames {
        return Err(CalibrationError::Degenerate);
    }
    let medoid = *poses
        .iter()
        .min_by(|a, b| {
            let score = |p: &&Extrinsics| {
                poses
                    .iter()
                    .map(|q| {
                        (p.center() - q.center()).norm() / config.max_center_deviation_m
                            + p.rotation.angle_to(&q.rotation) / config.max_rotation_deviation_rad
                    })
                    .sum::<f64>()
            };
            score(a).total_cmp(&score(b))
        })
        .ok_or(CalibrationError::Degenerate)?;
    let pixel_limit = config.max_frame_median_px_720 * intrinsics.size.height as f64 / 720.0;
    let mut inliers = Vec::new();
    let mut accepted_poses = Vec::new();
    let mut rejected = Vec::new();
    for (frame, estimate) in dataset.fit.iter().zip(&estimates) {
        let acceptable = estimate.as_ref().is_ok_and(|s| {
            (s.extrinsics.center() - medoid.center()).norm() <= config.max_center_deviation_m
                && s.extrinsics.rotation.angle_to(&medoid.rotation)
                    <= config.max_rotation_deviation_rad
                && geometry::percentile(&s.residuals_px, 0.5) <= pixel_limit
                && pnp::reprojection_residuals(
                    &frame.world_points,
                    &frame.image_points,
                    intrinsics,
                    medoid,
                )
                .is_ok_and(|r| geometry::percentile(&r, 0.5) <= pixel_limit)
        });
        if acceptable {
            inliers.push(frame);
            if let Ok(s) = estimate {
                accepted_poses.push(s.extrinsics);
            }
        } else {
            rejected.push(frame.id);
        }
    }
    if inliers.len() < config.min_inlier_frames {
        return Err(CalibrationError::Degenerate);
    }
    inliers.sort_by_key(|frame| frame.time);
    let solve_frames = |frames: &[&BoardObservation], initial| {
        let points: Vec<_> = frames
            .iter()
            .flat_map(|f| f.world_points.iter().copied())
            .collect();
        let pixels: Vec<_> = frames
            .iter()
            .flat_map(|f| f.image_points.iter().copied())
            .collect();
        pnp::refine_pose(&points, &pixels, intrinsics, initial)
    };
    let solution = solve_frames(&inliers, medoid)?;
    let pose = solution.extrinsics;
    // Contiguous temporal thirds make drift visible; validation data is never read.
    let mut subsets = Vec::new();
    for group in 0..3 {
        let frames: Vec<_> = inliers
            .iter()
            .enumerate()
            .filter(|(n, _)| n * 3 / inliers.len() == group)
            .map(|(_, f)| *f)
            .collect();
        if frames.is_empty() {
            continue;
        }
        subsets.push(solve_frames(&frames, pose)?.extrinsics);
    }
    let centers: Vec<_> = accepted_poses
        .iter()
        .map(|p| (p.center() - pose.center()).norm())
        .collect();
    let angles: Vec<_> = accepted_poses
        .iter()
        .map(|p| p.rotation.angle_to(&pose.rotation))
        .collect();
    let stability = ExtrinsicStability {
        center_spread_p95_m: geometry::percentile(&centers, 0.95),
        rotation_spread_p95_rad: geometry::percentile(&angles, 0.95),
        subset_center_max_m: subsets
            .iter()
            .map(|p| (p.center() - pose.center()).norm())
            .fold(0.0, f64::max),
        subset_rotation_max_rad: subsets
            .iter()
            .map(|p| p.rotation.angle_to(&pose.rotation))
            .fold(0.0, f64::max),
        subset_count: subsets.len(),
    };
    Ok(ExtrinsicCalibration {
        extrinsics: pose,
        stability,
        accepted_frame_ids: inliers.iter().map(|f| f.id).collect(),
        rejected_frame_ids: rejected,
        fit_residuals_px: solution.residuals_px,
        intrinsics: *intrinsics,
        fit_data: dataset.fit.clone(),
    })
}
