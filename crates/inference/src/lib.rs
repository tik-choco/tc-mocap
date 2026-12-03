//! `PoseEstimator2D` trait, model manifests, pre/post-processing.
//!
//! Backends (ONNX Runtime, future others) implement [`PoseEstimator2D`]. Outputs are
//! always mapped back to pixels of the full, unmirrored source frame.

use mocap_capture::Frame;
use mocap_core::Observation2D;
use serde::{Deserialize, Serialize};

pub mod hand;
pub mod joint_maps;
pub mod manifest;
pub mod postprocess;
pub mod preprocess;
pub mod roi;

/// Person region in source-frame pixels.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Roi {
    pub x: f32,
    pub y: f32,
    pub width: f32,
    pub height: f32,
}

/// One detected person. `track_id` is local to one camera/estimator.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct PersonPose2D {
    pub track_id: u32,
    pub roi: Roi,
    pub joints: Vec<Observation2D>,
    /// Optional face/hand points in full source-image pixels.
    #[serde(default)]
    pub details: Vec<mocap_core::DetailObservation2D>,
}

/// Static facts about the loaded model (from its manifest, verified at load).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct ModelInfo {
    pub model_id: String,
    pub revision: String,
    pub joint_schema_id: String,
    /// Execution provider actually active (detects silent CPU fallback).
    pub execution_provider: String,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct InferenceTiming {
    pub preprocess_us: u32,
    pub inference_us: u32,
    pub postprocess_us: u32,
}

#[derive(Debug, thiserror::Error)]
pub enum InferenceError {
    #[error("model manifest: {0}")]
    Manifest(String),
    #[error("model file hash mismatch")]
    HashMismatch,
    #[error("unsupported frame format")]
    UnsupportedFormat,
    #[error("runtime: {0}")]
    Runtime(String),
}

pub trait PoseEstimator2D: Send {
    fn info(&self) -> &ModelInfo;
    /// Estimate poses in `frame`. `roi` is a tracking hint; `None` forces detection.
    fn estimate(
        &mut self,
        frame: &Frame,
        roi: Option<Roi>,
    ) -> Result<(Vec<PersonPose2D>, InferenceTiming), InferenceError>;
}
