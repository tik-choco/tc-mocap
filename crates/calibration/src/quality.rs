use crate::{
    CalibrationError, Result,
    extrinsic::{CalibrationDataset, ExtrinsicCalibration},
    geometry,
};
use mocap_core::CameraModel;
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

/// Pixel error statistics; these do not establish absolute 3D accuracy.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ReprojectionStatistics {
    pub count: usize,
    pub mean_px: f64,
    pub median_px: f64,
    pub p95_px: f64,
    pub max_px: f64,
}

impl ReprojectionStatistics {
    /// Compute interpolated percentiles on finite nonnegative residual lengths.
    pub fn from_residuals(residuals: &[f64]) -> Result<Self> {
        if residuals.is_empty() || !residuals.iter().all(|v| v.is_finite() && *v >= 0.0) {
            return Err(CalibrationError::InvalidInput("reprojection statistics"));
        }
        Ok(Self {
            count: residuals.len(),
            mean_px: residuals.iter().map(|r| r / residuals.len() as f64).sum(),
            median_px: geometry::percentile(residuals, 0.5),
            p95_px: geometry::percentile(residuals, 0.95),
            max_px: residuals.iter().copied().fold(0.0, f64::max),
        })
    }
}

/// Explicit gates for admitting a calibrated camera.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CriterionKind {
    ReprojectionMedian,
    ReprojectionP95,
    FitFrameCount,
    ValidationFrameCount,
    Coverage,
    DepthRange,
    ViewingAngleSpread,
    PositiveDepth,
    ImageBounds,
    StableCenter,
    StableRotation,
    StabilitySubsets,
    ObservationTimeSpan,
}

/// One measured criterion; missing or nonfinite measurements fail closed.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Criterion {
    pub kind: CriterionKind,
    pub passed: bool,
    pub measured: Option<f64>,
    pub limit: f64,
}

/// Held-out pixel statistics and pass/fail for every admission criterion.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct QualityReport {
    pub passed: bool,
    pub validation_reprojection: Option<ReprojectionStatistics>,
    pub criteria: Vec<Criterion>,
}

impl QualityReport {
    /// Recheck aggregate status when loading a caller-supplied profile.
    pub fn all_passed(&self) -> bool {
        const KINDS: [CriterionKind; 13] = [
            CriterionKind::ReprojectionMedian,
            CriterionKind::ReprojectionP95,
            CriterionKind::FitFrameCount,
            CriterionKind::ValidationFrameCount,
            CriterionKind::Coverage,
            CriterionKind::DepthRange,
            CriterionKind::ViewingAngleSpread,
            CriterionKind::PositiveDepth,
            CriterionKind::ImageBounds,
            CriterionKind::StableCenter,
            CriterionKind::StableRotation,
            CriterionKind::StabilitySubsets,
            CriterionKind::ObservationTimeSpan,
        ];
        self.passed
            && self.validation_reprojection.as_ref().is_some_and(|s| {
                s.count > 0
                    && [s.mean_px, s.median_px, s.p95_px, s.max_px]
                        .iter()
                        .all(|v| v.is_finite() && *v >= 0.0)
                    && s.median_px <= s.p95_px
                    && s.p95_px <= s.max_px
                    && s.mean_px <= s.max_px
            })
            && self.criteria.len() == KINDS.len()
            && KINDS
                .iter()
                .all(|k| self.criteria.iter().filter(|c| c.kind == *k).count() == 1)
            && self.criteria.iter().all(|c| {
                c.passed
                    && c.limit.is_finite()
                    && c.limit > 0.0
                    && c.measured.is_some_and(|v| {
                        if !v.is_finite() || v < 0.0 {
                            return false;
                        }
                        match c.kind {
                            CriterionKind::ReprojectionMedian
                            | CriterionKind::ReprojectionP95
                            | CriterionKind::StableCenter
                            | CriterionKind::StableRotation => v <= c.limit,
                            _ => v >= c.limit,
                        }
                    })
            })
    }
}

/// Initial design limits; tune diversity limits using independent measurements.
#[derive(Debug, Clone, Copy)]
pub struct QualityConfig {
    pub min_fit_frames: usize,
    pub min_validation_frames: usize,
    pub grid_columns: usize,
    pub grid_rows: usize,
    pub min_grid_occupancy: f64,
    pub min_depth_range_m: f64,
    pub min_angle_spread_rad: f64,
    pub max_center_spread_m: f64,
    pub max_rotation_spread_rad: f64,
    pub min_time_span_s: f64,
}

impl Default for QualityConfig {
    fn default() -> Self {
        Self {
            min_fit_frames: 8,
            min_validation_frames: 4,
            grid_columns: 4,
            grid_rows: 3,
            min_grid_occupancy: 0.5,
            min_depth_range_m: 0.3,
            min_angle_spread_rad: 15.0_f64.to_radians(),
            max_center_spread_m: 0.02,
            max_rotation_spread_rad: 2.0_f64.to_radians(),
            min_time_span_s: 1.0,
        }
    }
}

/// Validate the fitted camera using only held-out residuals, never fit residuals.
pub fn evaluate(
    calibration: &ExtrinsicCalibration,
    dataset: &CalibrationDataset,
    config: QualityConfig,
) -> Result<QualityReport> {
    if calibration.fit_data != dataset.fit() {
        return Err(CalibrationError::ValidationOverlap);
    }
    if config.min_fit_frames < 3
        || config.min_validation_frames < 1
        || !(1..=64).contains(&config.grid_columns)
        || !(1..=64).contains(&config.grid_rows)
        || !(0.0..=1.0).contains(&config.min_grid_occupancy)
        || config.min_grid_occupancy == 0.0
        || ![
            config.min_depth_range_m,
            config.min_angle_spread_rad,
            config.max_center_spread_m,
            config.max_rotation_spread_rad,
            config.min_time_span_s,
        ]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
    {
        return Err(CalibrationError::InvalidInput("quality limits"));
    }
    let camera = CameraModel {
        intrinsics: calibration.intrinsics,
        extrinsics: calibration.extrinsics(),
    };
    let mut residuals = Vec::new();
    let mut positive = true;
    let mut bounds = true;
    let mut grid = HashSet::new();
    let mut depths = Vec::new();
    let mut normals = Vec::new();
    let mut times = Vec::new();
    // Diversity includes accepted fit frames and all held-out frames.
    for frame in dataset
        .fit()
        .iter()
        .filter(|f| calibration.accepted_frame_ids.contains(&f.id()))
        .chain(dataset.validation())
    {
        let is_validation = dataset.validation().iter().any(|v| v.id() == frame.id());
        let mut center_depth = 0.0;
        for (point, pixel) in frame.world_points().iter().zip(frame.image_points()) {
            let depth = camera.extrinsics.world_to_camera(point).z;
            positive &= depth.is_finite() && depth > 1e-9;
            center_depth += depth / frame.world_points().len() as f64;
            if pixel.x >= 0.0
                && pixel.y >= 0.0
                && pixel.x < camera.intrinsics.size.width as f64
                && pixel.y < camera.intrinsics.size.height as f64
            {
                grid.insert((
                    (pixel.x / camera.intrinsics.size.width as f64 * config.grid_columns as f64)
                        as usize,
                    (pixel.y / camera.intrinsics.size.height as f64 * config.grid_rows as f64)
                        as usize,
                ));
            } else {
                bounds = false;
            }
            if is_validation && let Some(projected) = camera.project(point) {
                let r = (projected - pixel).norm();
                if r.is_finite() {
                    residuals.push(r);
                } else {
                    positive = false;
                }
            }
        }
        depths.push(center_depth);
        normals.push(frame.normal_world());
        times.push(frame.time().as_secs_f64());
    }
    let expected = dataset
        .validation()
        .iter()
        .map(|f| f.world_points().len())
        .sum::<usize>();
    let statistics = if residuals.len() == expected {
        Some(ReprojectionStatistics::from_residuals(&residuals)?)
    } else {
        None
    };
    let depth_range = depths.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        - depths.iter().copied().fold(f64::INFINITY, f64::min);
    let mut angle_spread: f64 = 0.0;
    for a in &normals {
        for b in &normals {
            angle_spread = angle_spread.max(a.dot(b).abs().clamp(0.0, 1.0).acos());
        }
    }
    let time_span = times.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        - times.iter().copied().fold(f64::INFINITY, f64::min);
    let mut criteria = Vec::new();
    let mut add = |kind, value: Option<f64>, limit: f64, minimum: bool| {
        let measured = value.filter(|v| v.is_finite());
        criteria.push(Criterion {
            kind,
            measured,
            limit,
            passed: measured.is_some_and(|v| if minimum { v >= limit } else { v <= limit }),
        });
    };
    let scale = camera.intrinsics.size.height as f64 / 720.0;
    add(
        CriterionKind::ReprojectionMedian,
        statistics.as_ref().map(|s| s.median_px),
        2.0 * scale,
        false,
    );
    add(
        CriterionKind::ReprojectionP95,
        statistics.as_ref().map(|s| s.p95_px),
        5.0 * scale,
        false,
    );
    add(
        CriterionKind::FitFrameCount,
        Some(calibration.accepted_frame_ids.len() as f64),
        config.min_fit_frames as f64,
        true,
    );
    add(
        CriterionKind::ValidationFrameCount,
        Some(dataset.validation().len() as f64),
        config.min_validation_frames as f64,
        true,
    );
    add(
        CriterionKind::Coverage,
        Some(grid.len() as f64 / (config.grid_columns * config.grid_rows) as f64),
        config.min_grid_occupancy,
        true,
    );
    add(
        CriterionKind::DepthRange,
        Some(depth_range),
        config.min_depth_range_m,
        true,
    );
    add(
        CriterionKind::ViewingAngleSpread,
        Some(angle_spread),
        config.min_angle_spread_rad,
        true,
    );
    add(
        CriterionKind::PositiveDepth,
        Some(if positive { 1.0 } else { 0.0 }),
        1.0,
        true,
    );
    add(
        CriterionKind::ImageBounds,
        Some(if bounds { 1.0 } else { 0.0 }),
        1.0,
        true,
    );
    add(
        CriterionKind::StableCenter,
        Some(
            calibration
                .stability
                .center_spread_p95_m
                .max(calibration.stability.subset_center_max_m),
        ),
        config.max_center_spread_m,
        false,
    );
    add(
        CriterionKind::StableRotation,
        Some(
            calibration
                .stability
                .rotation_spread_p95_rad
                .max(calibration.stability.subset_rotation_max_rad),
        ),
        config.max_rotation_spread_rad,
        false,
    );
    add(
        CriterionKind::StabilitySubsets,
        Some(calibration.stability.subset_count as f64),
        3.0,
        true,
    );
    add(
        CriterionKind::ObservationTimeSpan,
        Some(time_span),
        config.min_time_span_s,
        true,
    );
    Ok(QualityReport {
        passed: criteria.iter().all(|c| c.passed),
        validation_reprojection: statistics,
        criteria,
    })
}
