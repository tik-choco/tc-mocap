//! Bounded corner-only workflow shared by USB and phone adapters.

use crate::{
    CalibrationError, Result,
    backend::IntrinsicView,
    board::Board,
    extrinsic::{BoardObservation, CalibrationDataset, ExtrinsicConfig, calibrate_extrinsics},
    geometry,
    intrinsic::{self, IntrinsicConfig, IntrinsicResult},
    pnp,
    profile::{CalibrationProfile, CameraConfiguration, Crop, FocusCondition},
    quality::{Criterion, CriterionKind, QualityConfig, QualityReport, ReprojectionStatistics},
};
use mocap_core::{CameraKey, HostTime, ImageSize, Mat3, Point3, Vec3};
use nalgebra::Vector2;
use serde::{Deserialize, Serialize};
use std::collections::HashSet;

/// Explicit sensor metadata; no lens or crop is inferred from wire messages.
#[derive(Debug, Clone)]
pub struct SessionConfig {
    pub lens_id: String,
    pub crop: Crop,
    pub intrinsic: IntrinsicConfig,
    pub quality: QualityConfig,
    pub min_corners: usize,
    pub min_interval_s: f64,
    pub max_views: usize,
    pub max_world_motion_px: f64,
}

impl SessionConfig {
    /// Standard gates with caller-supplied sensor geometry.
    pub fn new(lens_id: String, crop: Crop) -> Self {
        Self {
            lens_id,
            crop,
            intrinsic: Default::default(),
            quality: Default::default(),
            min_corners: 8,
            min_interval_s: 0.25,
            max_views: 80,
            max_world_motion_px: 1.0,
        }
    }
}

/// Short UI hint without corners, images, or free-form messages.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum SessionHint {
    MoveToUncoveredArea { cell: usize },
    TiltMore,
    MoveCloser,
    MoveFarther,
    HoldStill,
    Ready,
}

/// Aggregate progress and a bounded grid bitmap for a UI overlay.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct SessionProgress {
    pub kept_fit_views: usize,
    pub kept_validation_views: usize,
    pub coverage_fraction: f64,
    pub grid_columns: usize,
    pub grid_rows: usize,
    pub grid_occupancy: Vec<bool>,
    pub tilt_spread_degrees: f64,
    /// Approximate before fitting; fitted depth spread is gated again.
    pub distance_spread_m: f64,
    pub ready_for_intrinsics: bool,
    pub world_stills: usize,
    pub world_time_span_s: f64,
    pub hint: SessionHint,
}

/// Decision for one frame; rejected frames never enter either partition.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum ViewDecision {
    Accepted { validation: bool },
    TooFewCorners,
    InvalidCorners,
    RateLimited,
    Duplicate,
    NotNovel,
    Degenerate,
    HoldStill,
    WrongStage,
    Full,
}

#[derive(Clone)]
struct KeptView {
    id: u64,
    time: HostTime,
    view: IntrinsicView,
    normal: Vec3,
    distance: f64,
}

/// No I/O or images. Callers provide authenticated, host-mapped timestamps.
pub struct CalibrationSession {
    configuration: CameraConfiguration,
    board: Board,
    config: SessionConfig,
    kept: Vec<KeptView>,
    grid: Vec<bool>,
    bins: HashSet<(i32, i32, i32, usize)>,
    last_time: Option<HostTime>,
    next_id: u64,
    fitted: Option<IntrinsicResult>,
    world: Option<Vec<KeptView>>,
    last_hint: Option<SessionHint>,
    geometry_ready: bool,
}

impl CalibrationSession {
    /// Validate metadata and bounded configuration before accepting observations.
    pub fn new(
        camera: CameraKey,
        board: Board,
        size: ImageSize,
        focus: FocusCondition,
        config: SessionConfig,
    ) -> Result<Self> {
        board.validate()?;
        let configuration = CameraConfiguration {
            camera,
            lens_id: config.lens_id.clone(),
            resolution: size,
            crop: config.crop,
            focus,
        };
        configuration.validate()?;
        let q = config.quality;
        if config.min_corners < 4
            || config.min_corners < config.intrinsic.min_corners
            || config.max_views < 16
            || config.max_views > 128
            || !(1..=16).contains(&q.grid_columns)
            || !(1..=16).contains(&q.grid_rows)
            || q.min_fit_frames < 8
            || q.min_validation_frames < 4
            || q.min_fit_frames.saturating_add(q.min_validation_frames) > config.max_views
            || q.min_grid_occupancy < 0.5
            || q.min_grid_occupancy > 1.0
            || q.min_depth_range_m < 0.3
            || q.min_angle_spread_rad < 15_f64.to_radians()
            || q.max_center_spread_m > 0.02
            || q.max_rotation_spread_rad > 2_f64.to_radians()
            || q.min_time_span_s < 1.0
            || ![
                q.min_grid_occupancy,
                q.min_depth_range_m,
                q.min_angle_spread_rad,
                q.max_center_spread_m,
                q.max_rotation_spread_rad,
                q.min_time_span_s,
                config.min_interval_s,
                config.max_world_motion_px,
            ]
            .iter()
            .all(|x| x.is_finite() && *x > 0.0)
            || config.min_interval_s < 0.25
            || config.max_world_motion_px > 1.0
        {
            return Err(CalibrationError::InvalidInput("session configuration"));
        }
        let grid = vec![false; q.grid_columns * q.grid_rows];
        Ok(Self {
            configuration,
            board,
            config,
            kept: Vec::new(),
            grid,
            bins: HashSet::new(),
            last_time: None,
            next_id: 0,
            fitted: None,
            world: None,
            last_hint: None,
            geometry_ready: false,
        })
    }

    /// Keep novel coverage/tilt/depth bins; every fourth kept view is validation.
    pub fn push_view(&mut self, time: HostTime, corners: &[(u32, f64, f64)]) -> ViewDecision {
        if self.world.is_some() {
            return ViewDecision::WrongStage;
        }
        if self.kept.len() >= self.config.max_views {
            return ViewDecision::Full;
        }
        if !self.time_is_new(time) {
            return ViewDecision::RateLimited;
        }
        let view = match self.make_view(corners) {
            Ok(v) => v,
            Err(e) => return e,
        };
        if self.kept.iter().any(|k| duplicate(&k.view, &view, 1.0)) {
            return ViewDecision::Duplicate;
        }
        let (normal, distance) = match approximate_pose(&view) {
            Ok(v) => v,
            Err(_) => return ViewDecision::Degenerate,
        };
        let cells = self.cells(&view);
        let new_cell = cells.iter().any(|&c| !self.grid[c]);
        let center = view
            .image_points
            .iter()
            .fold(Vector2::zeros(), |s, p| s + p)
            / view.image_points.len() as f64;
        let bin = (
            (normal.x.atan2(normal.z) / 10_f64.to_radians()).floor() as i32,
            (normal.y.atan2(normal.z) / 10_f64.to_radians()).floor() as i32,
            (distance / 0.1).floor() as i32,
            self.cell(center),
        );
        if !new_cell && self.bins.contains(&bin) {
            return ViewDecision::NotNovel;
        }
        self.bins.insert(bin);
        for c in cells {
            self.grid[c] = true;
        }
        let validation = self.kept.len() % 4 == 3;
        self.kept.push(KeptView {
            id: self.next_id,
            time,
            view,
            normal,
            distance,
        });
        self.next_id += 1;
        self.fitted = None;
        self.last_hint = None;
        // Distortion can imitate perspective tilt in raw homographies. Before
        // advertising Ready, confirm that a distortion-aware bundle fit actually
        // constrains both tilt axes. This runs only until geometry is established.
        if !self.geometry_ready {
            let p = self.progress();
            let q = self.config.quality;
            if p.kept_fit_views >= q.min_fit_frames
                && p.kept_validation_views >= q.min_validation_frames
                && p.coverage_fraction >= q.min_grid_occupancy
                && p.tilt_spread_degrees.to_radians() >= q.min_angle_spread_rad
                && p.distance_spread_m >= q.min_depth_range_m
            {
                let fit: Vec<_> = self
                    .kept
                    .iter()
                    .enumerate()
                    .filter(|(n, _)| n % 4 != 3)
                    .map(|(_, k)| k.view.clone())
                    .collect();
                self.geometry_ready =
                    intrinsic::fit_intrinsics(&fit, self.config.intrinsic).is_ok();
            }
        }
        ViewDecision::Accepted { validation }
    }

    /// Report diversity, replacing approximate pose estimates after a successful fit.
    pub fn progress(&self) -> SessionProgress {
        let validation = self.kept.len() / 4;
        let fit = self.kept.len() - validation;
        let coverage = self.grid.iter().filter(|&&c| c).count() as f64 / self.grid.len() as f64;
        let (angle, depth) = diversity(
            &self.kept.iter().map(|k| k.normal).collect::<Vec<_>>(),
            &self.kept.iter().map(|k| k.distance).collect::<Vec<_>>(),
        );
        let q = self.config.quality;
        let ready = self.geometry_ready
            && fit >= q.min_fit_frames
            && validation >= q.min_validation_frames
            && coverage >= q.min_grid_occupancy
            && angle >= q.min_angle_spread_rad
            && depth >= q.min_depth_range_m;
        let hint = if let Some(h) = self.last_hint {
            h
        } else if ready {
            SessionHint::Ready
        } else if coverage < q.min_grid_occupancy {
            SessionHint::MoveToUncoveredArea {
                cell: self.grid.iter().position(|c| !c).unwrap_or(0),
            }
        } else if angle < q.min_angle_spread_rad || !self.geometry_ready {
            SessionHint::TiltMore
        } else if depth < q.min_depth_range_m {
            if self.kept.last().is_some_and(|k| k.distance > 1.0) {
                SessionHint::MoveCloser
            } else {
                SessionHint::MoveFarther
            }
        } else {
            SessionHint::MoveToUncoveredArea {
                cell: self.grid.iter().position(|c| !c).unwrap_or(0),
            }
        };
        let world = self.world.as_deref().unwrap_or(&[]);
        SessionProgress {
            kept_fit_views: fit,
            kept_validation_views: validation,
            coverage_fraction: coverage,
            grid_columns: q.grid_columns,
            grid_rows: q.grid_rows,
            grid_occupancy: self.grid.clone(),
            tilt_spread_degrees: angle.to_degrees(),
            distance_spread_m: depth,
            ready_for_intrinsics: ready,
            world_stills: world.len(),
            world_time_span_s: time_span(world),
            hint,
        }
    }

    /// Fit the fit partition, then independently solve each held-out view's pose.
    pub fn fit_intrinsics(&mut self) -> Result<IntrinsicResult> {
        if self.world.is_some() {
            return Err(CalibrationError::InvalidInput(
                "world stage already started",
            ));
        }
        if !self.progress().ready_for_intrinsics {
            return Err(CalibrationError::Degenerate);
        }
        let fit: Vec<_> = self
            .kept
            .iter()
            .enumerate()
            .filter(|(n, _)| n % 4 != 3)
            .map(|(_, k)| k.view.clone())
            .collect();
        let mut result = intrinsic::fit_intrinsics(&fit, self.config.intrinsic)?;
        let mut residuals = Vec::new();
        let mut normals = Vec::new();
        let mut distances = Vec::new();
        for (n, k) in self.kept.iter().enumerate() {
            let pose = if n % 4 == 3 {
                pnp::solve_pnp(
                    &k.view.model_points,
                    &k.view.image_points,
                    &result.intrinsics,
                )?
            } else {
                result.view_poses[n - n / 4]
            };
            normals.push(pose.rotation * Vec3::z());
            distances.push(
                k.view
                    .model_points
                    .iter()
                    .map(|p| pose.world_to_camera(p).z)
                    .sum::<f64>()
                    / k.view.model_points.len() as f64,
            );
            if n % 4 == 3 {
                residuals.extend(pnp::reprojection_residuals(
                    &k.view.model_points,
                    &k.view.image_points,
                    &result.intrinsics,
                    pose,
                )?);
            }
        }
        let (angle, depth) = diversity(&normals, &distances);
        if angle < self.config.quality.min_angle_spread_rad
            || depth < self.config.quality.min_depth_range_m
        {
            return Err(CalibrationError::Degenerate);
        }
        let stats = ReprojectionStatistics::from_residuals(&residuals)?;
        let scale = result.intrinsics.size.height as f64 / 720.0;
        if stats.median_px > 2.0 * scale || stats.p95_px > 5.0 * scale {
            return Err(CalibrationError::InvalidInput("intrinsic validation gates"));
        }
        result.validation_reprojection = Some(stats);
        for ((k, normal), distance) in self.kept.iter_mut().zip(normals).zip(distances) {
            k.normal = normal;
            k.distance = distance;
        }
        self.fitted = Some(result.clone());
        Ok(result)
    }

    /// Require the user to place the board still, face-up on the floor at the origin.
    pub fn begin_world_capture(&mut self) -> Result<()> {
        if self.fitted.is_none() || self.world.is_some() {
            return Err(CalibrationError::InvalidInput("world stage transition"));
        }
        self.world = Some(Vec::new());
        self.last_hint = Some(SessionHint::HoldStill);
        Ok(())
    }

    /// Space distinct stills; compare against the first still to detect gradual drift.
    pub fn push_world_view(&mut self, time: HostTime, corners: &[(u32, f64, f64)]) -> ViewDecision {
        let Some(world) = &self.world else {
            return ViewDecision::WrongStage;
        };
        if world.len() >= self.config.max_views {
            return ViewDecision::Full;
        }
        if !self.time_is_new(time) {
            return ViewDecision::RateLimited;
        }
        let view = match self.make_view(corners) {
            Ok(v) => v,
            Err(e) => return e,
        };
        let Some(result) = &self.fitted else {
            return ViewDecision::WrongStage;
        };
        let pose = match pnp::solve_pnp(&view.model_points, &view.image_points, &result.intrinsics)
        {
            Ok(p) => p,
            Err(_) => return ViewDecision::Degenerate,
        };
        let Some(world) = self.world.as_ref() else {
            return ViewDecision::WrongStage;
        };
        if let Some(first) = world.first() {
            let first_pose = match pnp::solve_pnp(
                &first.view.model_points,
                &first.view.image_points,
                &result.intrinsics,
            ) {
                Ok(p) => p,
                Err(_) => return ViewDecision::Degenerate,
            };
            if (pose.center() - first_pose.center()).norm()
                > self.config.quality.max_center_spread_m
                || pose.rotation.angle_to(&first_pose.rotation)
                    > self.config.quality.max_rotation_spread_rad
                || !duplicate(&first.view, &view, self.config.max_world_motion_px)
            {
                self.last_hint = Some(SessionHint::HoldStill);
                return ViewDecision::HoldStill;
            }
            if world.iter().any(|k| {
                k.view.model_points == view.model_points && k.view.image_points == view.image_points
            }) {
                return ViewDecision::Duplicate;
            }
        }
        let Some(world) = self.world.as_mut() else {
            return ViewDecision::WrongStage;
        };
        let validation = world.len() % 4 == 3;
        world.push(KeptView {
            id: self.next_id,
            time,
            view,
            normal: Vec3::y(),
            distance: pose.translation.norm(),
        });
        self.next_id += 1;
        self.last_hint = Some(if world.len() >= 4 && time_span(world) >= 1.0 {
            SessionHint::Ready
        } else {
            SessionHint::HoldStill
        });
        ViewDecision::Accepted { validation }
    }

    /// Validate both stages and return floor-frame world-to-camera geometry.
    pub fn finish(&self, created_at: String) -> Result<CalibrationProfile> {
        let result = self.fitted.as_ref().ok_or(CalibrationError::Degenerate)?;
        let world = self.world.as_ref().ok_or(CalibrationError::Degenerate)?;
        if world.len() < 4 || time_span(world) < 1.0 {
            return Err(CalibrationError::Degenerate);
        }
        let observations = world
            .iter()
            .map(|k| {
                BoardObservation::new(
                    k.id,
                    k.time,
                    k.view
                        .model_points
                        .iter()
                        .copied()
                        .map(board_point_to_world)
                        .collect(),
                    k.view.image_points.clone(),
                    Vec3::y(),
                )
            })
            .collect::<Result<Vec<_>>>()?;
        let (fit, validation): (Vec<_>, Vec<_>) = observations
            .into_iter()
            .enumerate()
            .partition(|(n, _)| n % 4 != 3);
        let dataset = CalibrationDataset::new(
            fit.into_iter().map(|(_, v)| v).collect(),
            validation.into_iter().map(|(_, v)| v).collect(),
        )?;
        let calibration =
            calibrate_extrinsics(&dataset, &result.intrinsics, ExtrinsicConfig::default())?;
        let mut positive = dataset.fit().iter().chain(dataset.validation()).all(|v| {
            v.world_points().iter().all(|p| {
                let depth = calibration.extrinsics().world_to_camera(p).z;
                depth.is_finite() && depth > 1e-9
            })
        });
        let size = result.intrinsics.size;
        let bounds = self.kept.iter().chain(world).all(|k| {
            k.view.image_points.iter().all(|p| {
                p.x >= 0.0 && p.x < size.width as f64 && p.y >= 0.0 && p.y < size.height as f64
            })
        });
        let mut errors = Vec::new();
        for v in dataset.validation() {
            errors.extend(pnp::reprojection_residuals(
                v.world_points(),
                v.image_points(),
                &result.intrinsics,
                calibration.extrinsics(),
            )?);
        }
        let world_stats = ReprojectionStatistics::from_residuals(&errors)?;
        let intrinsic_stats = result
            .validation_reprojection
            .as_ref()
            .ok_or(CalibrationError::Degenerate)?;
        // Aggregate actual residuals, while gating the worst independent stage.
        let worst_median = intrinsic_stats.median_px.max(world_stats.median_px);
        let worst_p95 = intrinsic_stats.p95_px.max(world_stats.p95_px);
        for (_, k) in self.kept.iter().enumerate().filter(|(n, _)| n % 4 == 3) {
            let pose = pnp::solve_pnp(
                &k.view.model_points,
                &k.view.image_points,
                &result.intrinsics,
            )?;
            positive &= k
                .view
                .model_points
                .iter()
                .all(|p| pose.world_to_camera(p).z > 1e-9);
            errors.extend(pnp::reprojection_residuals(
                &k.view.model_points,
                &k.view.image_points,
                &result.intrinsics,
                pose,
            )?);
        }
        for ((_, k), pose) in self
            .kept
            .iter()
            .enumerate()
            .filter(|(n, _)| n % 4 != 3)
            .zip(&result.view_poses)
        {
            positive &= k
                .view
                .model_points
                .iter()
                .all(|p| pose.world_to_camera(p).z > 1e-9);
        }
        let stats = ReprojectionStatistics::from_residuals(&errors)?;
        let p = self.progress();
        let q = self.config.quality;
        let s = calibration.stability();
        let scale = result.intrinsics.size.height as f64 / 720.0;
        let measurements = [
            (
                CriterionKind::ReprojectionMedian,
                worst_median,
                2.0 * scale,
                false,
            ),
            (
                CriterionKind::ReprojectionP95,
                worst_p95,
                5.0 * scale,
                false,
            ),
            (
                CriterionKind::FitFrameCount,
                p.kept_fit_views as f64,
                q.min_fit_frames as f64,
                true,
            ),
            (
                CriterionKind::ValidationFrameCount,
                p.kept_validation_views as f64,
                q.min_validation_frames as f64,
                true,
            ),
            (
                CriterionKind::Coverage,
                p.coverage_fraction,
                q.min_grid_occupancy,
                true,
            ),
            (
                CriterionKind::DepthRange,
                p.distance_spread_m,
                q.min_depth_range_m,
                true,
            ),
            (
                CriterionKind::ViewingAngleSpread,
                p.tilt_spread_degrees.to_radians(),
                q.min_angle_spread_rad,
                true,
            ),
            (CriterionKind::PositiveDepth, f64::from(positive), 1.0, true),
            (CriterionKind::ImageBounds, f64::from(bounds), 1.0, true),
            (
                CriterionKind::StableCenter,
                s.center_spread_p95_m.max(s.subset_center_max_m),
                q.max_center_spread_m,
                false,
            ),
            (
                CriterionKind::StableRotation,
                s.rotation_spread_p95_rad.max(s.subset_rotation_max_rad),
                q.max_rotation_spread_rad,
                false,
            ),
            (
                CriterionKind::StabilitySubsets,
                s.subset_count as f64,
                3.0,
                true,
            ),
            (
                CriterionKind::ObservationTimeSpan,
                time_span(world).min(time_span(&self.kept)),
                q.min_time_span_s,
                true,
            ),
        ];
        let criteria: Vec<_> = measurements
            .into_iter()
            .map(|(kind, v, limit, min)| Criterion {
                kind,
                measured: Some(v),
                limit,
                passed: v.is_finite() && if min { v >= limit } else { v <= limit },
            })
            .collect();
        let profile = CalibrationProfile {
            method: Default::default(),
            world: Default::default(),
            vr_source: Default::default(),
            vr_anchored: None,
            body_anchored: None,
            configuration: self.configuration.clone(),
            intrinsics: result.intrinsics,
            extrinsics: calibration.extrinsics(),
            quality: QualityReport {
                passed: criteria.iter().all(|c| c.passed),
                validation_reprojection: Some(stats),
                criteria,
            },
            created_at,
        };
        profile.validate()?;
        Ok(profile)
    }

    fn time_is_new(&mut self, time: HostTime) -> bool {
        if self.last_time.is_some_and(|last| {
            (time.0 as i128 - last.0 as i128) < (self.config.min_interval_s * 1e9) as i128
        }) {
            return false;
        }
        self.last_time = Some(time);
        true
    }
    fn make_view(
        &self,
        corners: &[(u32, f64, f64)],
    ) -> std::result::Result<IntrinsicView, ViewDecision> {
        if corners.len() < self.config.min_corners {
            return Err(ViewDecision::TooFewCorners);
        }
        let board = self
            .board
            .corners()
            .map_err(|_| ViewDecision::InvalidCorners)?;
        if corners.len() > board.len() {
            return Err(ViewDecision::InvalidCorners);
        }
        let mut seen = HashSet::new();
        let mut points = Vec::new();
        let mut pixels = Vec::new();
        let mut sorted = corners.to_vec();
        sorted.sort_by_key(|c| c.0);
        let size = self.configuration.resolution;
        for (id, u, v) in sorted {
            if !seen.insert(id)
                || !u.is_finite()
                || !v.is_finite()
                || u < 0.0
                || v < 0.0
                || u >= size.width as f64
                || v >= size.height as f64
            {
                return Err(ViewDecision::InvalidCorners);
            }
            let corner = board.get(id as usize).ok_or(ViewDecision::InvalidCorners)?;
            points.push(corner.position);
            pixels.push(Vector2::new(u, v));
        }
        Ok(IntrinsicView {
            model_points: points,
            image_points: pixels,
            size,
        })
    }
    fn cell(&self, p: Vector2<f64>) -> usize {
        let q = self.config.quality;
        let size = self.configuration.resolution;
        (p.y / size.height as f64 * q.grid_rows as f64) as usize * q.grid_columns
            + (p.x / size.width as f64 * q.grid_columns as f64) as usize
    }
    fn cells(&self, v: &IntrinsicView) -> HashSet<usize> {
        v.image_points.iter().map(|&p| self.cell(p)).collect()
    }
}

/// Floor placement: (board x, board y, board z) -> (x, -z, y).
/// Board -Z points up; the outer board corner is the world origin.
pub fn board_point_to_world(p: Point3) -> Point3 {
    Point3::new(p.x, -p.z, p.y)
}

fn approximate_pose(v: &IntrinsicView) -> Result<(Vec3, f64)> {
    let points: Vec<_> = v
        .model_points
        .iter()
        .map(|p| Vector2::new(p.x, p.y))
        .collect();
    let h = intrinsic::homography(&points, &v.image_points)?;
    let f = v.size.width as f64;
    let ki = Mat3::new(
        1.0 / f,
        0.0,
        -(v.size.width as f64) / 2.0 / f,
        0.0,
        1.0 / f,
        -(v.size.height as f64) / 2.0 / f,
        0.0,
        0.0,
        1.0,
    );
    let a = ki * h;
    let x = a.column(0).into_owned();
    let y = a.column(1).into_owned();
    let scale = 2.0 / (x.norm() + y.norm());
    let normal = x
        .cross(&y)
        .try_normalize(1e-10)
        .ok_or(CalibrationError::Degenerate)?;
    Ok((normal, a[(2, 2)] * scale))
}
fn duplicate(a: &IntrinsicView, b: &IntrinsicView, limit: f64) -> bool {
    let mut errors = Vec::new();
    for (p, pixel) in a.model_points.iter().zip(&a.image_points) {
        if let Some(n) = b.model_points.iter().position(|q| q == p) {
            errors.push((pixel - b.image_points[n]).norm());
        }
    }
    errors.len() >= 4 && geometry::percentile(&errors, 0.95) <= limit
}
fn diversity(normals: &[Vec3], distances: &[f64]) -> (f64, f64) {
    let angle = normals
        .iter()
        .flat_map(|a| {
            normals
                .iter()
                .map(move |b| a.dot(b).clamp(-1.0, 1.0).acos())
        })
        .fold(0.0, f64::max);
    let depth = if distances.is_empty() {
        0.0
    } else {
        distances.iter().copied().fold(f64::NEG_INFINITY, f64::max)
            - distances.iter().copied().fold(f64::INFINITY, f64::min)
    };
    (angle, depth)
}
fn time_span(views: &[KeptView]) -> f64 {
    match (views.first(), views.last()) {
        (Some(a), Some(b)) => (b.time.0 as i128 - a.time.0 as i128) as f64 * 1e-9,
        _ => 0.0,
    }
}
