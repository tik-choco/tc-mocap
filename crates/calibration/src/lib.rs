//! Local calibration in metres and distorted source-image pixels.
//!
//! Pure Rust geometry and intrinsic fitting are cross-checked against OpenCV on
//! synthetic data (ADR 0006). Board detection lives in `mocap-charuco`; the
//! backend's image-detection entry point still returns `Unavailable`.

pub mod auto_alignment;
pub mod backend;
pub mod board;
pub mod body_anchored;
pub mod extrinsic;
mod geometry;
pub mod intrinsic;
pub mod monitor;
pub mod pnp;
pub mod profile;
pub mod quality;
pub mod session;
pub mod vr_alignment;
pub mod vr_anchored;

pub use backend::{CalibrationBackend, RustBackend};
pub use body_anchored::{
    BodyAnchoredCalibration, BodyAnchoredConfig, BodyAnchoredError, BodyAnchoredGate,
    BodyAnchoredHint, BodyAnchoredProgress, BodyAnchoredReport, BodyCameraCalibration,
    BodyCrossCameraResiduals, BodyOptimizationDiagnostics, BodyPixelResiduals, BodyWorldConfidence,
    BodyWorldEvidence,
};

/// Calibration failures without input coordinates or image contents.
#[derive(Debug, thiserror::Error)]
pub enum CalibrationError {
    #[error("calibration operation unavailable: {0}")]
    Unavailable(&'static str),
    #[error("invalid calibration input: {0}")]
    InvalidInput(&'static str),
    #[error("degenerate calibration geometry")]
    Degenerate,
    #[error("point is not at positive camera depth")]
    NonPositiveDepth,
    #[error("numerical calibration solver failed")]
    NumericalFailure,
    #[error("fit and validation observations must be independent")]
    ValidationOverlap,
}

pub(crate) type Result<T> = std::result::Result<T, CalibrationError>;
