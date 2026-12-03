use crate::{CalibrationError, Result, board::Board, pnp};
use mocap_core::{Extrinsics, ImageSize, Intrinsics, Point3};
use nalgebra::Vector2;

/// Borrowed grayscale image; no image storage or logging is performed.
pub struct CalibrationImage<'a> {
    pub size: ImageSize,
    pub stride: usize,
    pub pixels: &'a [u8],
}

/// Decoded corner in distorted, unmirrored image pixels.
#[derive(Debug, Clone, PartialEq)]
pub struct DetectedCorner {
    pub id: u32,
    pub pixel: Vector2<f64>,
}

/// One intrinsic-calibration view with explicit point correspondence.
#[derive(Debug, Clone)]
pub struct IntrinsicView {
    pub model_points: Vec<Point3>,
    pub image_points: Vec<Vector2<f64>>,
    pub size: ImageSize,
}

/// Boundary for corner detection and geometry implementations.
pub trait CalibrationBackend: Send + Sync {
    /// Detect board corners, or return a clear backend availability error.
    fn detect_board(
        &self,
        image: &CalibrationImage<'_>,
        board: &Board,
    ) -> Result<Vec<DetectedCorner>>;
    /// Fit intrinsics from multiple independently observed views.
    fn calibrate_intrinsics(&self, views: &[IntrinsicView]) -> Result<Intrinsics>;
    /// Fit a world-to-camera rigid pose with known intrinsics.
    fn solve_pnp(
        &self,
        model_points: &[Point3],
        image_points: &[Vector2<f64>],
        intrinsics: &Intrinsics,
    ) -> Result<Extrinsics>;
}

/// Pure Rust geometry backend; image detection is supplied by the caller.
#[derive(Debug, Default)]
pub struct RustBackend;

impl CalibrationBackend for RustBackend {
    fn detect_board(&self, _: &CalibrationImage<'_>, _: &Board) -> Result<Vec<DetectedCorner>> {
        Err(CalibrationError::Unavailable(
            "image board detection requires a detector adapter",
        ))
    }

    fn calibrate_intrinsics(&self, views: &[IntrinsicView]) -> Result<Intrinsics> {
        Ok(crate::intrinsic::fit_intrinsics(views, Default::default())?.intrinsics)
    }

    fn solve_pnp(
        &self,
        model_points: &[Point3],
        image_points: &[Vector2<f64>],
        intrinsics: &Intrinsics,
    ) -> Result<Extrinsics> {
        pnp::solve_pnp(model_points, image_points, intrinsics)
    }
}
