//! ONNX Runtime boundary (dynamically loaded, pinned version).

mod dylib;
pub mod estimator;
pub mod runtime;

pub use estimator::{EstimatorConfig, ModelPaths, RtmPoseEstimator};
pub use runtime::{ModelSession, Provider, RuntimeConfig};
