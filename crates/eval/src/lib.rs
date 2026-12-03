//! Local synthetic replay through protocol, clocks, lifecycle, fusion and Unity coordinates.
//! Accuracy uses one fixed rigid transform, never fitted to the output.

mod head_hand;
mod metrics;
mod replay;
mod scenarios;

pub use head_hand::{
    DetailFaultWindow, HandSizeReport, HandSweepReport, HeadHandReport, HeadHandSuiteReport,
    Quantiles, evaluate_hand_sweep, evaluate_head_hand_suite,
};
pub use metrics::{
    CameraDiagnostics, CameraJump, Distribution, FaultComparison, GapMetrics, Report, RoleMetrics,
    StateCounts, StateSample, SuiteReport,
};
pub use replay::{EvalError, EvalOptions, evaluate, evaluate_suite};
pub use scenarios::{SCENARIOS, scenario};

/// Required caveat on every report.
pub const DISCLAIMER: &str = "synthetic data — not a real-world accuracy measurement";

#[cfg(test)]
mod tests;
